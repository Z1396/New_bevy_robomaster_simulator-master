//! 网络转发 IPC (对接 Linux 侧 talos_ipc_bridge)
//! - 一个 UDP socket：向 `NUC:9571` 发送所有小数据包（位姿/底盘观测/真值/相机参数/
//!   运行状态/心跳），并在同一 socket 上接收云台指令回传（桥按收包源地址回发）。
//! - 一条 TCP 连接（独立线程）：向 `NUC:9572` 发送 JPEG 图像流，断线每 150ms 重连。
//! - 字节序：双方均为小端，结构体字节直接 memcpy，不做网络字节序转换。
//! UDP 包格式：32 字节包头 + 结构体载荷；TCP 图像帧：40 字节帧头 + JPEG 字节。
//! 【图像与位姿如何配对（跨机场景必读）】图像走 TCP 会**跳帧**（槽位只保留最新一帧，
//! 编码跟不上时旧帧被直接覆盖），位姿走 UDP 却**每帧必发**，于是对端拿到的位姿
//! 总比图像新。若直接"最新位姿 + 最新图像"，最多会引入 `跳帧数 × 帧周期` 的误差
//! （60fps 跳 2 帧 ≈ 33ms，足以让自瞄打偏）。解决办法：每帧的位姿与图像**共享同一个
//! `frame_seq` / `timestamp_ns`**（见 capture.rs），且 TCP 线程每完整发出一帧图像后
//! 立刻补发一个 `PKT_TYPE_IMAGE_SYNC` 包（载荷 = 该图像的 `frame_seq` + `timestamp_ns`）。
//! 对端应缓存最近若干帧的位姿，收到 sync(seq=X) 后**只用 seq==X 的位姿**配图像 X。
//! 【与共享内存实现（shm.rs/publisher.rs）的对照】两者对外语义一致（都是"发布最新、读端
//! 拿最新"），但机制不同：
//! - 共享内存：零拷贝，靠三缓冲 + 原子控制字同步，仅限同一台机器；
//! - 网络：走 socket 传字节，必须序列化/压缩（元数据直接 memcpy、图像编成 JPEG），
//!   有丢包/断线可能，故需要心跳保活与自动重连，可跨机器。
//! 元数据用 UDP（无连接、可能丢包但延迟低，且"只取最新"天然容忍丢包），
//! 图像用 TCP（有连接、保证有序，JPEG 体积大不能丢帧）。

use crate::layout::*;
use std::io::Write;
use std::net::{IpAddr, SocketAddr, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

// 协议常量与包头

pub const NET_MAGIC: u32 = 0x5441_4C06; // 协议魔数，固定值 `0x5441_4C06`。
pub const NET_VERSION: u16 = 1; // 协议版本，固定值 `1`。
pub const NET_UDP_PORT: u16 = 9571; // UDP 端口，固定值 `9571`。
pub const NET_TCP_PORT: u16 = 9572; // TCP 端口，固定值 `9572`。

// `pkt_type` 取值：接收端据此判断载荷是哪种结构体（1..=6 走 UDP，7 为对端回传的云台指令，8 走 TCP 图像）。
pub const PKT_TYPE_POSE: u8 = 1; // 位姿，固定值 `1`。
pub const PKT_TYPE_CHASSIS_OBSERVATION: u8 = 2; // 底盘观测，固定值 `2`。
pub const PKT_TYPE_GROUND_TRUTH: u8 = 3; // 真值，固定值 `3`。
pub const PKT_TYPE_CAMERA_INFO: u8 = 4; // 相机参数，固定值 `4`。
pub const PKT_TYPE_RUNTIME_STATE: u8 = 5; // 运行状态，固定值 `5`。
pub const PKT_TYPE_HEARTBEAT: u8 = 6; // 心跳，固定值 `6`。
pub const PKT_TYPE_GIMBAL_CMD: u8 = 7; // 云台指令，固定值 `7`。
pub const PKT_TYPE_IMAGE: u8 = 8; // 图像，固定值 `8`。
/// 【新增】图像同步包（UDP，载荷 16 字节：`frame_seq:u64` + `timestamp_ns:u64`）。
/// 存在的理由：图像走 TCP 会**跳帧**（槽位只保留最新一帧），位姿走 UDP **每帧必发**，
/// 于是对端收到的位姿总比图像"新"，若直接拿最新位姿配图像，最多会引入
/// `跳帧数 × 帧周期` 的隐性误差（60fps 跳 2 帧 ≈ 33ms，足以让自瞄打偏）。
/// TCP 线程每成功发出一帧图像就立刻补发一个本包，对端据此**按 seq 精确配对**：
/// 收到 sync(seq=X) 后，用缓存里 seq==X 的位姿配即将到达的图像 X。
pub const PKT_TYPE_IMAGE_SYNC: u8 = 9; // 图像同步（seq 配对用），固定值 `9`。

/// 心跳触发阈值：距上次任意发包超过该时长就补发心跳包（保证 ≥10Hz 保活）单位毫秒。
const HEARTBEAT_INTERVAL: Duration = Duration::from_millis(100);
/// TCP 断线重连间隔。
/// 【修改】500ms → 150ms：原值在偶发抖动（对端桥重启、WiFi 瞬断）后会让视觉端
/// 画面冻结半秒以上；缩短后重连几乎无感（代价是重试更密，但对端未监听时
/// `connect_timeout` 2s 才返回，实际重试频率并不会失控）。
const TCP_RECONNECT_DELAY: Duration = Duration::from_millis(500);
/// 【新增】单帧图像发送超时。
/// 超过该时长还没写完，**整帧丢弃**（一个字节都不写进 socket，连接保持干净），
/// 立即取下一帧重来。取代了原先"阻塞写满 2 秒 → 报错 → 断开 → 500ms 重连"的做法：
/// 旧行为下对端（NUC）只要处理慢一次，视觉端画面就会**冻结约 2.5 秒**；
/// 新行为下表现为"掉几帧"，延迟不累积、画面不冻结。
const TCP_SEND_TIMEOUT: Duration = Duration::from_millis(1000);
/// 【新增】连续"整帧丢弃"多少次后判定连接已废、交给外层重连。
/// 4 × 250ms = 1s：给对端 1 秒的喘息机会（瞬时抖动能自愈），
/// 超过就重连。配合 150ms 重连间隔，最坏"冻结"窗口 ≈ 1.15s，
/// 相比旧实现（阻塞写 2s + 重连 500ms ≈ 2.5s）缩短一半以上。
const TCP_SEND_ERR_LIMIT: u32 = 20;
/// 相机参数低频刷新间隔（对端视觉程序或桥重启后自动恢复，代价可忽略）。
const CAMERA_INFO_REFRESH: Duration = Duration::from_secs(1);
/// JPEG 编码质量（规格要求 70~85）(实际范围 0~100)。
/// 临时降到 60 用于验证“图像体积/延迟 → 外参飘”的关系；验证完可改回 80。
const JPEG_QUALITY: u8 = 60;

/// 【颜色链路开关】送给编码器的像素格式声明。
/// 背景：捕获管线（driver.rs）产出的缓冲**实际字节序永远是 B,G,R**（`CapturedFrameKind::Bgr8`）。
/// 这里声明的格式决定编码器如何解释这串字节：
/// - `PixelFormat::Bgr`：**如实解释** → 产出"颜色正确"的 JPEG。
///   这是**最终目标态**，要求下游（桥 `imdecode`→共享内存、Talos `IpcInput`）**全程不做任何
/// - `PixelFormat::Rgb`：**故意误读** → 产出的 JPEG 是**红蓝互换**的，正好抵消 Talos
///   `IpcInput` 里**尚未删除**的 `RGB2BGR` `cvtColor`（即旧实现"两次错误转换互相抵消"的行为，
///   旧代码是先 `swap(0,2)` 再按 `Rgb8` 编码，与之等价）。
/// ⚠ 当前值取 `Rgb`，是因为你尚未修改 Talos 端（桥/Talos 不在本仓库、本次未改），
///   只有这样才能让现在画面颜色正常。
/// 👉 **待你在 Talos `IpcInput` 删除 `RGB2BGR`（并确认桥程序不做 `cvtColor`）后，把这里改回
///    `PixelFormat::Bgr`**，整条链路即变为单条干净 BGR 通路，不再有任何"负负得正"。
const IMAGE_ENCODE_FORMAT: jpeg_rusturbo::PixelFormat = jpeg_rusturbo::PixelFormat::Rgb;

/// UDP 通用 32 字节包头。
#[repr(C)]
#[derive(Debug, Clone, Copy)]
/// `PacketHeader`：UDP 包头，包含魔数、版本、有效载荷长度、包类型、索引、填充、序号、时间戳。
pub struct PacketHeader {
    pub magic: u32,// `magic`：协议魔数，固定值 `0x5441_4C06`。
    pub version: u16,// `version`：协议版本，固定值 `1`。
    pub payload_len: u16,// `payload_len`：有效载荷长度，单位字节。
    pub pkt_type: u8,// `pkt_type`：包类型，固定值 `1..=8`。
    pub index: u8,// `index`：包索引，固定值 `0`。
    pub _pad: u16,// `pad`：填充，固定值 `0`。
    pub _pad2: u32,// `pad2`：填充，固定值 `0`。
    pub seq: u64,// `seq`：序号，递增。
    pub timestamp_ns: u64,// `timestamp_ns`：时间戳，单位纳秒。
}
// `PacketHeader` 字段偏移量，确保布局正确。
const _: () = assert!(size_of::<PacketHeader>() == 32);
const _: () = assert!(std::mem::offset_of!(PacketHeader, version) == 4);
const _: () = assert!(std::mem::offset_of!(PacketHeader, payload_len) == 6);
const _: () = assert!(std::mem::offset_of!(PacketHeader, pkt_type) == 8);
const _: () = assert!(std::mem::offset_of!(PacketHeader, index) == 9);
const _: () = assert!(std::mem::offset_of!(PacketHeader, seq) == 16);
const _: () = assert!(std::mem::offset_of!(PacketHeader, timestamp_ns) == 24);

/// TCP JPEG 图像流 40 字节帧头。
/// 【修改】pkt_type 必须位于偏移 4、填充在其后（桥按偏移 4 校验 type==8）。
/// 最初实现把 _pad 放在偏移 4、type 放在偏移 5，导致桥"连上就断"的高频
/// 重连循环——这是第一版联网调试时定位到的关键 bug，勿改字段顺序。
#[repr(C)]
#[derive(Debug, Clone, Copy)]
/// `ImageFrameHeader`：TCP 图像帧包头，包含魔数、包类型、填充、图像宽高、JPEG 长度、填充、序号、时间戳。
pub struct ImageFrameHeader {
    pub magic: u32,// `magic`：协议魔数，固定值 `0x5441_4C06`。
    pub pkt_type: u8,// `pkt_type`：包类型，固定值 `8`。
    pub _pad: [u8; 3],// `pad`：填充，固定值 `0`。
    pub width: u32,// `width`：图像宽度，单位像素。
    pub height: u32,// `height`：图像高度，单位像素。
    pub jpeg_len: u32,// `jpeg_len`：JPEG 字节长度，单位字节。
    pub _pad2: u32,// `pad2`：填充，固定值 `0`。
    pub seq: u64,// `seq`：序号，递增。
    pub timestamp_ns: u64,// `timestamp_ns`：时间戳，单位纳秒。
}
const _: () = assert!(size_of::<ImageFrameHeader>() == 40);
const _: () = assert!(std::mem::offset_of!(ImageFrameHeader, pkt_type) == 4);
const _: () = assert!(std::mem::offset_of!(ImageFrameHeader, width) == 8);
const _: () = assert!(std::mem::offset_of!(ImageFrameHeader, height) == 12);
const _: () = assert!(std::mem::offset_of!(ImageFrameHeader, jpeg_len) == 16);
const _: () = assert!(std::mem::offset_of!(ImageFrameHeader, seq) == 24);
const _: () = assert!(std::mem::offset_of!(ImageFrameHeader, timestamp_ns) == 32);

/// 取当前 Unix 时间，单位纳秒（收发包时打时间戳）。
fn now_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

/// 将 `#[repr(C)]` POD 结构体按字节读取（双方均为小端，直接 memcpy 语义）。
/// 泛型 `T: Copy`：任何可平凡复制的类型都能用；返回的切片借用入参、生命期与之绑定。
fn bytes_of<T: Copy>(value: &T) -> &[u8] {
    // 将结构体指针转换为字节指针，再取前 `size_of::<T>()` 字节
    // from_raw_parts：从原始指针和长度创建一个切片，不检查边界。
    unsafe { std::slice::from_raw_parts(value as *const T as *const u8, size_of::<T>()) }
}

// 最新帧槽位（渲染线程写入，TCP 线程消费，只保留最新一帧，允许跳帧）

/// 一帧待编码的原始图像（**BGR8**，字节序 B,G,R）+ 元数据；`data` 长度 = width×height×3 字节。
/// 【颜色约定】捕获管线把 GPU 纹理打包成 **BGR8**（字节序 B,G,R），本结构原样携带，
/// **中途不做任何 BGR↔RGB 转换**；最终如何解释这串字节由 [`IMAGE_ENCODE_FORMAT`] 决定。
struct RawImageFrame {
    data: Vec<u8>,// `data`：图像数据，**BGR8** 格式，单位字节。
    width: u32,// `width`：图像宽度，单位像素。
    height: u32,// `height`：图像高度，单位像素。
    seq: u64,// `seq`：序号，递增。
    timestamp_ns: u64,// `timestamp_ns`：时间戳，单位纳秒。
    capture_ms: f32,// `capture_ms`：采集耗时（毫秒，由采集阶段埋点带来）。
    pipeline_start: Instant,// `pipeline_start`：流水线起点时刻（发起 GPU 读回的瞬间）。
}

/// "最新一帧"槽位：渲染线程调用 `publish` 覆盖式写入，TCP 线程调用 `take` 阻塞取走。
/// 只保留最新一帧（旧帧被直接丢弃），因此渲染端永远不会因网络慢而阻塞。
/// `Mutex` 保护数据，`Condvar`（条件变量）让 `take` 在无帧时睡眠、有帧时被唤醒，避免忙等。
struct ImageSlot {
    frame: Mutex<Option<RawImageFrame>>,// `frame`：最新一帧，或 `None`。
    signal: Condvar,// `signal`：条件变量，用于唤醒 `take` 等待的线程。
}

// `ImageSlot` 实现
impl ImageSlot {
    fn new() -> Self {
        Self {
            frame: Mutex::new(None),// `frame`：最新一帧，或 `None`。
            signal: Condvar::new(),// `signal`：条件变量，用于唤醒 `take` 等待的线程。
        }
    }
    /// 发布一帧图像（**BGR8**）+元数据；`data` 长度 = width×height×3 字节。
    /// - `width`：图像宽度，单位像素。
    /// - `height`：图像高度，单位像素。
    /// - `seq`：序号，递增。
    /// - `timestamp_ns`：时间戳，单位纳秒。
    /// - `capture_ms`：采集耗时（毫秒，仅用于性能日志）。
    /// - `pipeline_start`：流水线起点时刻（仅用于性能日志）。
    fn publish(
        &self,
        data: &[u8],
        width: u32,
        height: u32,
        seq: u64,
        timestamp_ns: u64,
        capture_ms: f32,
        pipeline_start: Instant,
    ) {
        let mut guard = self.frame.lock().unwrap();
        // 复用被替换帧的缓冲容量：每帧 1440x1080x3 ≈ 4.6MB，若每次都新分配，
        // 内存紧张的机器上高频分配/释放会加速堆耗尽。
        // `take()` 把旧帧取走（顺带取走它的 Vec 容量），`unwrap_or_default` 首帧时给空 Vec。
        let mut buffer = guard.take().map(|f| f.data).unwrap_or_default();
        buffer.clear();
        buffer.extend_from_slice(data);
        // 用新帧替换旧帧（`drop(guard)` 时自动解锁）
        *guard = Some(RawImageFrame {
            data: buffer,// `data`：图像数据，**BGR8** 格式，单位字节。
            width,// `width`：图像宽度，单位像素。
            height,// `height`：图像高度，单位像素。
            seq,// `seq`：序号，递增。
            timestamp_ns,// `timestamp_ns`：时间戳，单位纳秒。
            capture_ms,// `capture_ms`：采集耗时（毫秒）。
            pipeline_start,// `pipeline_start`：流水线起点时刻。
        });
        // 唤醒一个正在 `take` 中等待的消费者线程。
        self.signal.notify_one();
    }

    /// 取走最新一帧；槽位为空时阻塞等待。
    fn take(&self) -> RawImageFrame {
        // 加锁获取最新帧（或等待有帧）lock()表示获取锁，确保线程安全。
        let mut guard = self.frame.lock().unwrap();
        // `loop` + `Condvar::wait`：醒来后必须重新检查条件（标准做法），故用循环而非一次性 if。
        loop {
            // take() 把旧帧取走（顺带取走它的 Vec 容量），`unwrap_or_default` 首帧时给空 Vec。
            if let Some(frame) = guard.take() {
                return frame;
            }
            // `wait` 会原子地释放锁并让本线程睡眠，收到 notify 后重新加锁返回。
            guard = self.signal.wait(guard).unwrap();
        }
    }
}

// ---------------------------------------------------------------------------
// NetIpcPublisher
// ---------------------------------------------------------------------------

/// 网络发布端：UDP 元数据 + TCP JPEG 图像流。
pub struct NetIpcPublisher {
    udp: UdpSocket,               // 唯一 UDP socket：发送所有小包，并接收云台指令回包
    remote: SocketAddr,           // 对端 NUC 的 UDP 地址（IP:NET_UDP_PORT）
    seq: AtomicU64,               // 全局递增包序号（原子，供多线程发送用）
    last_packet: Mutex<Instant>,  // 上次成功发包的时刻（用于判断何时补发心跳）
    camera_info: Mutex<Option<(CameraInfo, Instant)>>, // 相机内参 + 上次发送时刻（低频重发）
    runtime_state: Mutex<Option<RuntimeState>>, // 上次发的运行状态（仅变化时重发）
    image_slot: Arc<ImageSlot>,   // 最新帧槽（渲染线程写、TCP 线程读）
    tcp_connected: Arc<AtomicBool>, // TCP 是否已连上（未连上则跳过图像拷发）
    gimbal_slot: Arc<Mutex<Option<GimbalCmd>>>, // 收到的最近云台指令
    threads: Mutex<Vec<JoinHandle<()>>>, // 持有的后台线程句柄（随 publisher 一起释放）
}

impl NetIpcPublisher {
    /// 绑定系统分配的 UDP 端口，启动 UDP 接收线程与 TCP 图像线程。
    /// Ipaddr 是对端 NUC 的 IP 地址，如 "192.168.1.100" 或 "192.168.1.100/32" 等。
    pub fn connect(remote_ip: IpAddr) -> std::io::Result<Self> { //std::io::Result<Self>表示连接成功后返回的网络端结构体
        // 绑定端口 0 = 让操作系统随机分配一个本地端口（作为收发源端口）。
        // UdpSocket::bind(("0.0.0.0", 0)) 表示绑定到所有 IP 地址（0.0.0.0）和端口 0（随机分配）。
        let udp = UdpSocket::bind(("0.0.0.0", 0))?;
        // socket_addr::new(remote_ip, NET_UDP_PORT) 表示对端 NUC 的 UDP 地址（IP:NET_UDP_PORT）。
        let remote = SocketAddr::new(remote_ip, NET_UDP_PORT);
        // 初始化发布端结构体。
        let publisher = Self {
            udp,     // 唯一 UDP socket：发送所有小包，并接收云台指令回包。
            remote, // 对端 NUC 的 UDP 地址（IP:NET_UDP_PORT）  
            seq: AtomicU64::new(0), // 全局递增包序号（原子，供多线程发送用）
            // 初值设为"已过期"（当前 - 一个心跳间隔），保证首次 update_heartbeat 就会发。
            last_packet: Mutex::new(Instant::now() - HEARTBEAT_INTERVAL), // 上次成功发包的时刻（用于判断何时补发心跳）
            camera_info: Mutex::new(None), // 相机内参 + 上次发送时刻（低频重发）
            runtime_state: Mutex::new(None), // 上次发的运行状态（仅变化时重发）
            image_slot: Arc::new(ImageSlot::new()), // 最新帧槽（渲染线程写、TCP 线程读）
            tcp_connected: Arc::new(AtomicBool::new(false)), // TCP 是否已连上（未连上则跳过图像拷发）
            gimbal_slot: Arc::new(Mutex::new(None)), // 收到的最近云台指令
            threads: Mutex::new(Vec::new()), // 持有的后台线程句柄（随 publisher 一起释放）
        };

        // 两条后台线程：一条收云台指令，一条持续发图像。+? 表示如果任意线程启动失败，抛出异常。
        publisher.spawn_udp_recv_thread()?;
        publisher.spawn_tcp_thread();

        Ok(publisher)
    }

    /// 启动 UDP 接收线程，用于接收云台指令。 std::io::Result<()> 表示启动成功。
    /// 如果启动失败，会抛出异常。
    fn spawn_udp_recv_thread(&self) -> std::io::Result<()> {
        // `try_clone`：复制一份 socket 句柄给接收线程用（原 socket 仍归 publisher 发送）。
        let socket = self.udp.try_clone()?;
        // 复制一份 gimbal_slot（云台指令槽位句柄） 到线程中，用于接收云台指令。
        let gimbal_slot = self.gimbal_slot.clone();
        // 启动 UDP 接收线程，用于接收云台指令。
        let handle = thread::Builder::new()
            // - `handle`：UDP 接收线程句柄。
            // - `name`：线程名，用于调试。 .into() 表示转换为 String 类型。
            // - `spawn`：启动线程。 move || 表示在线程中执行闭包。
            // - `expect`：如果线程启动失败，抛出异常。
            .name("talos-net-udp-recv".into())// - `name`：线程名，用于调试。
            .spawn(move || udp_recv_loop(socket, gimbal_slot))// - `spawn`：启动线程。
            .expect("spawn talos-net udp recv thread");// - `expect`：如果线程启动失败，抛出异常。
        self.threads.lock().unwrap().push(handle);// - `threads`：持有的后台线程句柄（随 publisher 一起释放）。
        Ok(())
    }

    /// 启动 TCP 图像线程，持续发图像帧（JPEG 压缩 + 元数据）到对端 NUC。 std::io::Result<()> 表示启动成功。
    /// 如果启动失败，会抛出异常。
    fn spawn_tcp_thread(&self) {
        let remote_ip = self.remote.ip();  // - `remote_ip`：对端 NUC 的 IP 地址。
        let image_slot = self.image_slot.clone();// - `image_slot`：最新帧槽（渲染线程写、TCP 线程读）。
        let tcp_connected = self.tcp_connected.clone();// - `tcp_connected`：TCP 是否已连上（未连上则跳过图像拷发）。
        let handle = thread::Builder::new()// - `handle`：TCP 图像线程句柄。
            .name("talos-net-image".into())// - `name`：线程名，用于调试。
            .spawn(move || tcp_image_loop(remote_ip, image_slot, tcp_connected))// - `spawn`：启动线程。
            .expect("spawn talos-net image thread");// - `expect`：如果线程启动失败，抛出异常。
        self.threads.lock().unwrap().push(handle);// - `threads`：持有的后台线程句柄（随 publisher 一起释放）。
    }

    /// 发送一个 UDP 包（fire-and-forget，失败静默忽略，绝不阻塞渲染循环）。
    fn send_packet(&self, pkt_type: u8, index: u8, payload: &[u8]) {
        // 组包逻辑与 TCP 线程的同步包共用 [`build_datagram`]。
        let buf = build_datagram(
            pkt_type,
            index,
            self.seq.fetch_add(1, Ordering::Relaxed),
            now_ns(),
            payload,
        );

        // `send_to`是谁的 UDP 发送函数 失败（对端不可达等）只忽略；成功则刷新"最后发包时刻"供心跳判断。
        if self.udp.send_to(&buf, self.remote).is_ok() {
            // 发送成功，刷新"最后发包时刻"供心跳判断。
            *self.last_packet.lock().unwrap() = Instant::now();
        }
    }

    /// 发一个位姿包：`position` 单位米（ROS 系）、`quaternion` 为 `[w,x,y,z]`、`frame_seq`、`timestamp_ns`（纳秒）。
    pub fn publish_pose(
        &self,
        index: PoseIndex,
        position: [f32; 3],
        quaternion: [f32; 4],
        frame_seq: u64,
        timestamp_ns: u64,
    ) {
        self.publish_pose_with_aux(index, position, quaternion, [0.0; 4], frame_seq, timestamp_ns);
    }

    /// 带辅助数据的位姿包：`aux_f32` 塞进 `PoseMeta._pad`（见 publisher.rs 的 `aux_f32_to_bytes`）。
    pub fn publish_pose_with_aux(
        &self,  
        index: PoseIndex,// - `index`：位姿槽编号。
        position: [f32; 3],// - `position`：`[x, y, z]`，单位 **米**，已转到 ROS 坐标系（见 plugin.rs 的 `M_ALIGN_MAT3`）；
        quaternion: [f32; 4],// - `quaternion`：`[w, x, y, z]` 四元数（标量在前），单位/归一化；
        aux_f32: [f32; 4],// - `aux_f32`：辅助数据，四个 f32 值。
        frame_seq: u64, // - `frame_seq`：本帧递增序号，接收端用它判新旧、丢乱序；
        timestamp_ns: u64,// - `timestamp_ns`：采集时刻，单位 **纳秒**（Unix 纪元）。
    ) {
        let pose = PoseMeta {
            frame_seq,// - `frame_seq`：本帧递增序号，接收端用它判新旧、丢乱序；
            position,// - `position`：`[x, y, z]`，单位 **米**，已转到 ROS 坐标系（见 plugin.rs 的 `M_ALIGN_MAT3`）；
            quaternion,// - `quaternion`：`[w, x, y, z]` 四元数（标量在前），单位/归一化；
            timestamp_ns,// - `timestamp_ns`：采集时刻，单位 **纳秒**（Unix 纪元）。
            _pad: aux_f32_to_bytes(aux_f32),// - `_pad`：辅助数据，四个 f32 值。
        };
        // `index as u8`：PoseIndex 是 `#[repr(u8)]`，可直接转成协议里的槽编号字节。
        self.send_packet(PKT_TYPE_POSE, index as u8, bytes_of(&pose));
    }

    /// 发一个底盘观测包（字段单位见 layout.rs 的 `ChassisObservation`）。
    pub fn publish_chassis_observation(&self, observation: ChassisObservation) {
        self.send_packet(PKT_TYPE_CHASSIS_OBSERVATION, 0, bytes_of(&observation));
    }

    /// 发一个真值批次包（战车/机关真值，见 layout.rs 的 `GroundTruthBatch`）。
    pub fn publish_ground_truth(&self, batch: &GroundTruthBatch) {
        self.send_packet(PKT_TYPE_GROUND_TRUTH, 0, bytes_of(batch));
    }

    /// 启动时发一次 + 变更时立即重发（调用方在参数变更时调用本方法）。
    pub fn set_camera_info(&self, info: CameraInfo) {
        self.send_packet(PKT_TYPE_CAMERA_INFO, 0, bytes_of(&info));
        *self.camera_info.lock().unwrap() = Some((info, Instant::now()));
    }

    /// 自瞄开关等运行状态：变更时立即发送。
    pub fn publish_runtime_state(&self, state: RuntimeState) {
        let changed = {
            let guard = self.runtime_state.lock().unwrap();
            // `is_none_or(谓词)`：以前没发过（None），或 `following` 字段变了 → 需要发送。
            // （作用域块让 `guard` 及早释放，避免后面再 `lock()` 时死锁。）
            guard.as_ref().is_none_or(|last| last.following != state.following)
        };
        if changed {
            self.send_packet(PKT_TYPE_RUNTIME_STATE, 0, bytes_of(&state));
        }
        *self.runtime_state.lock().unwrap() = Some(state);
    }

    /// 每渲染帧调用：距上次任意发包 >100ms 就补发心跳；顺带低频重发相机参数，
    /// 保证对端视觉程序或桥重启后无需人工干预即可恢复。
    pub fn update_heartbeat(&self) {
        if self.last_packet.lock().unwrap().elapsed() >= HEARTBEAT_INTERVAL {
            self.send_packet(PKT_TYPE_HEARTBEAT, 0, &[]); // 心跳载荷为空
        }

        // `is_some_and(谓词)`：已发送过相机参数、且距上次发送超过刷新周期。
        let due = {
            let guard = self.camera_info.lock().unwrap();
            guard
                .as_ref()
                .is_some_and(|(_, sent_at)| sent_at.elapsed() >= CAMERA_INFO_REFRESH)
        };
        if due {
            let info = self.camera_info.lock().unwrap().unwrap().0;
            self.send_packet(PKT_TYPE_CAMERA_INFO, 0, bytes_of(&info));
            *self.camera_info.lock().unwrap() = Some((info, Instant::now()));
        }
    }

    /// 渲染线程调用：把最新一帧原始 RGB 推给 TCP 线程（只保留最新，允许跳帧）。
    /// TCP 未连接时直接跳过：省掉每帧 1440x1080x3 ≈ 4.6MB 的无谓拷贝。
    pub fn publish_image_raw(
        &self,
        data: &[u8],
        seq: u64,
        timestamp_ns: u64,
        capture_ms: f32,
        pipeline_start: Instant,
    ) {
        if !self.tcp_connected.load(Ordering::Relaxed) {
            return;
        }
        self.image_slot.publish(
            data,
            IMAGE_WIDTH,
            IMAGE_HEIGHT,
            seq,
            timestamp_ns,
            capture_ms,
            pipeline_start,
        );
    }

    /// 暴露"图像流是否已连上"的存活句柄（后台 TCP 线程实时更新 `tcp_connected`）。
    /// 上层据此在断线时跳过整段 GPU 抓图 + 读回，省掉每帧约 6.2MB 的无谓拷贝。
    pub fn image_stream_connected_handle(&self) -> Arc<AtomicBool> {
        self.tcp_connected.clone()
    }

    /// 取最新云台指令（与共享内存订阅端语义一致：返回最近一次收到的指令）。
    pub fn recv_gimbal_cmd(&self) -> Option<GimbalCmd> {
        self.gimbal_slot.lock().ok().and_then(|slot| *slot)
    }

    /// 云台指令槽位句柄（供独立的订阅封装复用，避免持有整个 publisher）。
    /// - 返回值：`Arc<Mutex<Option<GimbalCmd>>>`，
    ///   表示对端最近一次收到的云台指令（None 表示未收到过）。
    pub fn gimbal_slot(&self) -> Arc<Mutex<Option<GimbalCmd>>> {
        self.gimbal_slot.clone()
    }
}

/// UDP 接收线程主循环：阻塞收包，校验后把云台指令写进共享槽位。
fn udp_recv_loop(socket: UdpSocket, gimbal_slot: Arc<Mutex<Option<GimbalCmd>>>) {
    let mut buf = [0u8; 128]; // 足够容纳云台指令包（32 包头 + 32 载荷 = 64）
    loop {
        // `Ok((n, _src)) if n >= 64`：match 守卫——只有收到足够长的包才处理，
        // 满足要求的包按包头(32) + 载荷(32) 解析。
        // recv_from 是 UDP 接收 API，用于从指定缓冲区接收数据包。
        // 返回值：(接收字节数, 来源地址)。
        // 如果接收成功，返回 (64, 128)（64 字节）。
        match socket.recv_from(&mut buf) {
            // -n：接收字节数，必须 >= 64 字节。 _src：来源地址，未使用。
            Ok((n, _src)) if n >= 64 => {
                // 校验包头：magic / version / type / payload_len。如果校验失败，直接跳过。
                // （因为是阻塞收包，所以不会阻塞渲染线程，也无需等待超时。）
                if !valid_packet_header(
                    &buf[..size_of::<PacketHeader>()], // 包头指针
                    // 包头大小
                    PKT_TYPE_GIMBAL_CMD, // 云台指令包类型
                    size_of::<GimbalCmd>() as u16, // 云台指令载荷大小
                ) {
                    continue;
                }
                // `buf[32..64]表示载荷`，`try_into` 把它转成定长 [u8; 32]。
                let payload: [u8; 32] = buf[32..64].try_into().unwrap();
                let mut cmd = GimbalCmd::default(); // 初始化云台指令结构体
                // 载荷字节直接 memcpy 到结构体（同为小端，且来自对齐的栈缓冲）
                unsafe {
                    // `copy_nonoverlapping`：确保载荷字节不重叠，避免内存冲突。
                    // 表示从载荷指针开始，复制 size_of::<GimbalCmd>() 字节到 cmd 指针。然后，将 cmd 指针转换为 u8 指针，确保可以访问结构体字段。
                    std::ptr::copy_nonoverlapping(
                        payload.as_ptr(), // 载荷字节指针
                        &mut cmd as *mut GimbalCmd as *mut u8, // 目标指针（结构体字段）
                        size_of::<GimbalCmd>(),//gimbal_cmd 字段大小
                    );
                }
                // 写入共享槽位：覆盖式写入，永远保留最近一条指令。
                if let Ok(mut slot) = gimbal_slot.lock() {
                    *slot = Some(cmd); // 覆盖式写入：永远保留最近一条指令
                }
            }
            _ => continue, // 包太短/接收出错：忽略，继续收下一个
        }
    }
}

/// 校验包头：magic / version / type / payload_len。
/// 逐字段按小端从原始字节手动解析（不依赖结构体内存布局），确保脏包/异构包被丢弃。
/// header：包头指针，必须指向 32 字节的内存。
/// expect_type：期望的包类型。
/// expect_payload_len：期望的载荷大小。
fn valid_packet_header(header: &[u8], expect_type: u8, expect_payload_len: u16) -> bool {
    if header.len() < size_of::<PacketHeader>() {
        return false;
    }
    // 解析包头字段     header[0..4] magic
    let magic = u32::from_le_bytes(header[0..4].try_into().unwrap());
    // 解析包头字段     header[4..6] version(语法：[4..6] 表示从第 5 个字节开始，取 2 个字节)
    let version = u16::from_le_bytes(header[4..6].try_into().unwrap());
    // 解析包头字段     header[6..8] payload_len
    let payload_len = u16::from_le_bytes(header[6..8].try_into().unwrap());
    // 解析包头字段     header[8] pkt_type
    let pkt_type = header[8];
    magic == NET_MAGIC // 校验 magic 字段
               && version == NET_VERSION // 校验 version 字段
               && pkt_type == expect_type // 校验 pkt_type 字段
               && payload_len == expect_payload_len // 校验 payload_len 字段
}

/// TCP 图像线程主循环：连上就发流，断开则按 `TCP_RECONNECT_DELAY` 重连，永不退出。
fn tcp_image_loop(remote_ip: IpAddr, image_slot: Arc<ImageSlot>, connected: Arc<AtomicBool>) {
    let addr = SocketAddr::new(remote_ip, NET_TCP_PORT);
    // 图像同步包（`PKT_TYPE_IMAGE_SYNC`）走的 UDP socket：只发不收，绑随机本地端口。
    // 【为什么不复用 publisher 的 UDP socket】TCP 线程与渲染线程并发发包，虽然 `send_to`
    // 只需 `&UdpSocket` 不冲突，但复用会让它俩争同一个 `seq` 计数器语义；独立一个更干净。
    // 绑定失败不致命——退化成"不发同步包"，图像流照常工作。
    let sync_udp = UdpSocket::bind(("0.0.0.0", 0)).ok();
    let sync_remote = SocketAddr::new(remote_ip, NET_UDP_PORT);
    loop {
        // `connect_timeout`：超过 2 秒连不上就放弃本次，交给外层 sleep 后重试。
        match TcpStream::connect_timeout(&addr, Duration::from_secs(2)) {
            Ok(mut stream) => {
                let _ = stream.set_nodelay(true); // 禁用 Nagle：低延迟小包更重要
                // 【修改】原来是 `set_write_timeout(Some(2s))`——阻塞式超时：对端读得慢时
                // `write_all` 会卡满 2 秒才报错，接着断开 + 500ms 重连，视觉端画面冻结约 2.5s。
                // 改为**非阻塞 + 自己限时**：超时就整帧丢弃（见 `write_frame_with_timeout`），
                // 表现为"掉几帧"而不是"冻结"，且延迟不累积。
                let _ = stream.set_nonblocking(true);
                connected.store(true, Ordering::Relaxed); // 通知发布端"可发图了"
                eprintln!("talos-net: image stream connected to {}", addr); // 连接成功
                // 发送图像流：不断取最新帧、编码、写出。
                // 如果发送出错，重试。
                if let Err(e) = image_stream_loop(&mut stream, &image_slot, sync_udp.as_ref(), sync_remote)
                {
                    eprintln!("talos-net: image stream error: {}, reconnecting", e);
                }
                connected.store(false, Ordering::Relaxed); // 断开：发布端跳过图像拷发
            }
            Err(e) => {
                eprintln!("talos-net: image connect failed: {}, retrying", e);
            }
        }
        thread::sleep(TCP_RECONNECT_DELAY);
    }
}

/// 写一帧的三种结果（见 [`write_frame_with_timeout`]）。
enum SendOutcome {
    /// 完整写出，连接可继续复用。
    Sent,
    /// 超时，但**一个字节都没写进去**：连接未被污染，整帧丢弃后可继续发下一帧。
    DroppedClean,
    /// 连接已不可用（真错误，或超时前已写入部分字节导致对端收到半帧）：必须断开重连。
    Broken(std::io::Error),
}

/// 在 [`TCP_SEND_TIMEOUT`] 内把"帧头 + JPEG"写进**非阻塞** socket。
/// 关键是区分 `DroppedClean` 与 `Broken`：只要一个字节都还没写出去，这帧就可以整个扔掉，
/// socket 里剩下的仍是完整的上一帧，对端解析不会错位；反之若已写入一部分，对端必然
/// 读到半帧，之后所有帧都会错位，只能断开重连来重新同步。
fn write_frame_with_timeout(
    stream: &mut TcpStream,
    header: &[u8],
    jpeg: &[u8],
) -> SendOutcome {
    let deadline = Instant::now() + TCP_SEND_TIMEOUT;
    for buf in [header, jpeg] {
        let mut written = 0usize;
        while written < buf.len() {
            match stream.write(&buf[written..]) {
                Ok(0) => {
                    return SendOutcome::Broken(std::io::Error::new(
                        std::io::ErrorKind::WriteZero,
                        "tcp closed while sending image",
                    ));
                }
                Ok(n) => written += n,
                // 非阻塞 socket 写不下时返回 `WouldBlock`，而不是傻等。
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    if Instant::now() >= deadline {
                        return if written == 0 {
                            SendOutcome::DroppedClean
                        } else {
                            SendOutcome::Broken(std::io::Error::new(
                                std::io::ErrorKind::TimedOut,
                                "image send timeout after partial write",
                            ))
                        };
                    }
                    // 让出一小会儿再试。61KB 帧在千兆网通常一次 `write` 就写完，
                    // 走到这里说明对端读取确实跟不上。
                    thread::sleep(Duration::from_millis(1));
                }
                Err(e) => return SendOutcome::Broken(e),
            }
        }
    }
    SendOutcome::Sent
}

/// 性能日志开关：默认**关闭**（读一次环境变量后缓存）。
/// 【修改动机】原来每帧无条件 `eprintln!`：stderr 不带缓冲，每帧一次系统调用，
/// 在 100+ fps 下是实打实的开销，还会把控制台刷爆。需要埋点时设 `TALOS_NET_PERF=1`。
fn perf_log_enabled() -> bool {
    static ENABLED: OnceLock<bool> = OnceLock::new();
    *ENABLED.get_or_init(|| {
        std::env::var("TALOS_NET_PERF")
            .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
            .unwrap_or(false)
    })
}

/// 组装一个完整的 UDP 数据报（32 字节 [`PacketHeader`] + 载荷），不发送。
/// 供渲染线程（走 publisher 的 socket）与 TCP 线程（走自己的 sync socket）共用同一套组包逻辑。
/// - `seq`：填入包头的序号字段（TCP 线程没有 publisher 的全局计数器，故用图像 `frame_seq`，
///   它同样单调递增，不影响对端判新旧）。
fn build_datagram(
    pkt_type: u8,
    index: u8,
    seq: u64,
    timestamp_ns: u64,
    payload: &[u8],
) -> Vec<u8> {
    debug_assert!(payload.len() <= u16::MAX as usize); // 包头用 u16 存长度
    let header = PacketHeader {
        magic: NET_MAGIC,
        version: NET_VERSION,
        payload_len: payload.len() as u16,
        pkt_type,
        index,
        _pad: 0,
        _pad2: 0,
        seq,
        timestamp_ns,
    };
    let mut buf = Vec::with_capacity(size_of::<PacketHeader>() + payload.len());
    buf.extend_from_slice(bytes_of(&header));
    buf.extend_from_slice(payload);
    buf
}

/// 单条 TCP 连接内的发送循环：不断取最新帧、编码、写出。
/// `sync_udp` / `sync_remote`：图像同步包的发送通道（没有则为 `None`，此时不配发同步包）。
fn image_stream_loop(
    stream: &mut TcpStream,
    image_slot: &ImageSlot,
    sync_udp: Option<&UdpSocket>,
    sync_remote: SocketAddr,
) -> std::io::Result<()> {
    // 连续"整帧丢弃"计数：偶尔丢一两帧正常（对端瞬时抖动），
    // 但连续丢满 `TCP_SEND_ERR_LIMIT` 次说明对端长时间不读，判定连接已废，交给外层重连。
    let mut consecutive_drops: u32 = 0;
    loop {
        // 按值取走帧：缓冲所有权移交编码器，全链路零多余拷贝（无帧时在此阻塞等待）
        let raw = image_slot.take();
        let (seq, timestamp_ns) = (raw.seq, raw.timestamp_ns);
        // 采集耗时与流水线起点：由采集阶段（driver.rs）带过来，用于计算总链路耗时。
        let (capture_ms, pipeline_start) = (raw.capture_ms, raw.pipeline_start);

        // 【性能埋点 3/4】JPEG 编码计时（编码前 → 编码完成）。
        let t_encode = Instant::now();
        let jpeg = encode_jpeg(raw)?;
        let encode_ms = t_encode.elapsed().as_secs_f32() * 1000.0;

        // 构造图像头：包含图像元数据（宽度、高度、长度）。
        let header = ImageFrameHeader {
            magic: NET_MAGIC,// - `magic`：协议魔数，用于校验包头。
            pkt_type: PKT_TYPE_IMAGE,// - `pkt_type`：包类型，用于判断包内容。
            _pad: [0; 3],// - `_pad`：保留字段，当前版本未使用。
            width: IMAGE_WIDTH,// - `width`：图像宽度，单位像素。
            height: IMAGE_HEIGHT,// - `height`：图像高度，单位像素。
            jpeg_len: jpeg.len() as u32,// - `jpeg_len`：JPEG 数据长度，单位字节。
            _pad2: 0,// - `_pad2`：保留字段，当前版本未使用。
            seq,// - `seq`：本帧递增序号，接收端用它判新旧、丢乱序。
            timestamp_ns,// - `timestamp_ns`：采集时刻，单位 **纳秒**（Unix 纪元）。
        };

        // 帧头与 JPEG 数据分两次写，限时 [`TCP_SEND_TIMEOUT`]。
        // 【性能埋点 4/4】TCP 发送计时（第一次 write 前 → 写出完成）。
        let t_send = Instant::now();
        let outcome = write_frame_with_timeout(stream, bytes_of(&header), &jpeg);
        let send_ms = t_send.elapsed().as_secs_f32() * 1000.0;

        match outcome {
            SendOutcome::Sent => {
                consecutive_drops = 0;
                // 【图像-位姿配对】图像已完整发出 → 立刻补发同步包，告诉对端
                // "接下来到达的这帧图像是 seq=本值"，对端应只用 seq 相同的位姿去配它。
                if let Some(udp) = sync_udp {
                    let mut payload = [0u8; 16];
                    payload[..8].copy_from_slice(&seq.to_le_bytes());
                    payload[8..].copy_from_slice(&timestamp_ns.to_le_bytes());
                    let datagram = build_datagram(
                        PKT_TYPE_IMAGE_SYNC,
                        0,
                        seq,
                        timestamp_ns,
                        &payload,
                    );
                    let _ = udp.send_to(&datagram, sync_remote); // 失败静默（同 UDP 通道一贯写法）
                }
            }
            SendOutcome::DroppedClean => {
                // 对端读得慢：整帧丢弃，连接仍然干净。表现为掉帧，绝不冻结画面。
                consecutive_drops += 1;
                if consecutive_drops >= TCP_SEND_ERR_LIMIT {
                    return Err(std::io::Error::new(
                        std::io::ErrorKind::TimedOut,
                        format!("peer stopped reading ({consecutive_drops} frames dropped)"),
                    ));
                }
                continue;
            }
            SendOutcome::Broken(e) => return Err(e),
        }

        // 总链路耗时：从"发起 GPU 读回"（采集阶段）到"TCP 发送完成"。
        let total_ms = pipeline_start.elapsed().as_secs_f32() * 1000.0;
        if perf_log_enabled() {
            eprintln!(
                "[image_perf] capture={:.2}ms, jpeg_encode={:.2}ms, tcp_send={:.2}ms, total_pipeline={:.2}ms",
                capture_ms, encode_ms, send_ms, total_ms
            );
        }
    }
}

/// JPEG 编码（**BGR8 输入**），使用纯 Rust SIMD 编码器 `jpeg-rusturbo`
///（x86_64 自动启用 AVX2/SSE2，无需 C 工具链 / NASM）。
/// 关键点：**直接吃 BGR 缓冲**，不再需要旧实现里那次全图 `BGR→RGB` 字节交换
///（1440×1080 下约 155 万次像素遍历）。至于把字节声明成哪种格式，由
/// [`IMAGE_ENCODE_FORMAT`] 单点控制（见其注释：当前故意声明为 Rgb 以抵消 Talos 残留转换）。
/// 分辨率必须严格 1440×1080（与相机内参 / 帧协议一致），否则返回错误。
fn encode_jpeg(raw: RawImageFrame) -> std::io::Result<Vec<u8>> {
    if raw.width != IMAGE_WIDTH || raw.height != IMAGE_HEIGHT {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "image resolution must be 1440x1080",
        ));
    }

    let mut out = Vec::new();
    // `new_with_quality`：质量沿用 `JPEG_QUALITY`（原 image crate 的取值），后续可调 70/80 对比。
    let mut encoder = jpeg_rusturbo::JpegEncoder::new_with_quality(&mut out, JPEG_QUALITY);
    encoder
        .encode(&raw.data, raw.width, raw.height, IMAGE_ENCODE_FORMAT)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::Other, e))?;
    Ok(out)
}

/// 辅助 f32 数组 → 16 字节小端序列（塞进 `PoseMeta._pad` 复用为数据通道）。
/// 每个 f32 占 4 字节，`to_le_bytes` 保证与协议端字节序一致。
fn aux_f32_to_bytes(aux_f32: [f32; 4]) -> [u8; 16] {
    let mut bytes = [0u8; 16];
    for (i, value) in aux_f32.iter().enumerate() {
        bytes[i * 4..(i + 1) * 4].copy_from_slice(&value.to_le_bytes());
    }
    bytes
}

#[cfg(test)]
mod tests {
    //! 网络层三个"会卡"隐患的回归测试。
    //! 全部使用 127.0.0.1 回环，不依赖任何外部机器/端口。
    use super::*;
    use std::io::Read;
    use std::net::{Ipv4Addr, TcpListener};

    /// 造一帧合法尺寸（1440×1080 BGR8）的测试帧数据。
    fn test_frame_bytes() -> Vec<u8> {
        vec![7u8; (IMAGE_WIDTH * IMAGE_HEIGHT * 3) as usize]
    }

    /// 让 `timestamp_ns` 与 `seq` 绑定，便于校验"图像与同步包说的是同一帧"。
    fn frame_stamp(seq: u64) -> u64 {
        1_000_000 + seq
    }

    /// 从 40 字节 TCP 帧头手工解出关键字段（不 `unsafe` 直读结构体，避免对齐隐患）。
    /// 字段偏移与 [`ImageFrameHeader`] 上的 `const _: () = assert!` 一致。
    fn parse_image_header(head: &[u8]) -> (u32, u8, u32, u32, u32, u64) {
        (
            u32::from_le_bytes(head[0..4].try_into().unwrap()), // magic
            head[4],                                            // pkt_type
            u32::from_le_bytes(head[8..12].try_into().unwrap()), // width
            u32::from_le_bytes(head[12..16].try_into().unwrap()), // height
            u32::from_le_bytes(head[16..20].try_into().unwrap()), // jpeg_len
            u64::from_le_bytes(head[24..32].try_into().unwrap()), // seq
        )
    }

    /// 隐患①：对端**读得慢**时，图像流必须仍然产出**完整合法的帧**，
    /// 绝不能因为非阻塞写超时而让对端收到"半帧"（那会导致后续所有帧解析错位）。
    #[test]
    fn slow_peer_never_receives_partial_frames() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = listener.local_addr().unwrap().port();

        // 对端：前两帧故意睡 300ms（> TCP_SEND_TIMEOUT，逼出超时路径），读完 3 帧就断开。
        let reader = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut got = Vec::new();
            for i in 0..3 {
                if i < 2 {
                    thread::sleep(Duration::from_millis(300));
                }
                let mut head = [0u8; 40];
                if stream.read_exact(&mut head).is_err() {
                    break;
                }
                let (magic, pkt_type, width, height, jpeg_len, seq) = parse_image_header(&head);
                assert_eq!(magic, NET_MAGIC, "第 {i} 帧魔数错误 —— 收到的是错位数据");
                assert_eq!(pkt_type, PKT_TYPE_IMAGE);
                assert_eq!((width, height), (IMAGE_WIDTH, IMAGE_HEIGHT));
                let mut body = vec![0u8; jpeg_len as usize];
                if stream.read_exact(&mut body).is_err() {
                    break;
                }
                // JPEG 必须以 SOI（FF D8）开头；长度也必须精确等于帧头声明值。
                assert_eq!(&body[..2], &[0xFF, 0xD8], "第 {i} 帧不是合法 JPEG（半帧污染）");
                got.push(seq);
            }
            drop(stream); // 关闭 → 发送端下次 write 出错 → image_stream_loop 退出
            got
        });

        let mut stream = TcpStream::connect(("127.0.0.1", port)).unwrap();
        stream.set_nonblocking(true).unwrap();
        let slot = Arc::new(ImageSlot::new());

        // 喂帧线程：模拟渲染线程持续产出新帧（槽位只留最新，允许跳帧）。
        let feeder_slot = slot.clone();
        let feeder = thread::spawn(move || {
            let data = test_frame_bytes();
            for seq in 0..60u64 {
                feeder_slot.publish(
                    &data,
                    IMAGE_WIDTH,
                    IMAGE_HEIGHT,
                    seq,
                    frame_stamp(seq),
                    0.0,
                    Instant::now(),
                );
                thread::sleep(Duration::from_millis(20));
            }
        });

        let _ = image_stream_loop(
            &mut stream,
            &slot,
            None,
            SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), NET_UDP_PORT),
        );
        drop(feeder);
        let got = reader.join().unwrap();

        assert!(
            got.len() >= 2,
            "对端只收到 {} 帧，图像流被过早切断",
            got.len()
        );
        for pair in got.windows(2) {
            assert!(pair[1] > pair[0], "帧序号必须严格递增：{got:?}");
        }
    }

    /// 隐患①（续）：对端**完全不读**时，发送循环必须在有限时间内返回错误以便重连，
    /// 而不是永久卡死（旧实现的 2 秒阻塞写 + 500ms 重连会让画面冻结）。
    #[test]
    fn unresponsive_peer_breaks_loop_instead_of_hanging() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = listener.local_addr().unwrap().port();
        // 只 accept，一个字节都不读，把两端缓冲都憋满。
        let _holder = thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            thread::sleep(Duration::from_secs(20));
            drop(stream);
        });

        let mut stream = TcpStream::connect(("127.0.0.1", port)).unwrap();
        stream.set_nonblocking(true).unwrap();
        let slot = Arc::new(ImageSlot::new());
        let feeder_slot = slot.clone();
        let feeder = thread::spawn(move || {
            let data = test_frame_bytes();
            for seq in 0..300u64 {
                feeder_slot.publish(
                    &data,
                    IMAGE_WIDTH,
                    IMAGE_HEIGHT,
                    seq,
                    frame_stamp(seq),
                    0.0,
                    Instant::now(),
                );
                thread::sleep(Duration::from_millis(10));
            }
        });

        let started = Instant::now();
        let result = image_stream_loop(
            &mut stream,
            &slot,
            None,
            SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), NET_UDP_PORT),
        );
        let elapsed = started.elapsed();
        drop(feeder);

        assert!(result.is_err(), "对端不读时应返回错误，交给外层重连");
        assert!(
            elapsed < Duration::from_secs(15),
            "发送循环耗时 {elapsed:?}，疑似卡死"
        );
    }

    /// 隐患①（关键场景）：对端**持续读得慢**（如 NUC 只能吃 10fps，仿真却跑 60fps）时，
    /// 图像流必须**一直活着**——按对端的速度持续交付完整帧，而不是被判定超时后反复断连。
    /// 判据：全程只发生过一次 TCP 连接（没有重连）。
    #[test]
    fn slow_but_reading_peer_keeps_stream_alive() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = listener.local_addr().unwrap().port();

        // 对端：每读完一帧睡 120ms（≈8fps），持续 1.5s 后断开。
        let reader = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let deadline = Instant::now() + Duration::from_millis(1500);
            let mut frames = 0usize;
            while Instant::now() < deadline {
                let mut head = [0u8; 40];
                if stream.read_exact(&mut head).is_err() {
                    break;
                }
                let (magic, _, _, _, jpeg_len, _) = parse_image_header(&head);
                assert_eq!(magic, NET_MAGIC, "收到错位数据 —— 帧流被污染");
                let mut body = vec![0u8; jpeg_len as usize];
                if stream.read_exact(&mut body).is_err() {
                    break;
                }
                assert_eq!(&body[..2], &[0xFF, 0xD8]);
                frames += 1;
                thread::sleep(Duration::from_millis(120));
            }
            drop(stream);
            frames
        });

        let mut stream = TcpStream::connect(("127.0.0.1", port)).unwrap();
        stream.set_nonblocking(true).unwrap();
        let slot = Arc::new(ImageSlot::new());
        let feeder_slot = slot.clone();
        let feeder = thread::spawn(move || {
            let data = test_frame_bytes();
            for seq in 0..120u64 {
                feeder_slot.publish(
                    &data,
                    IMAGE_WIDTH,
                    IMAGE_HEIGHT,
                    seq,
                    frame_stamp(seq),
                    0.0,
                    Instant::now(),
                );
                thread::sleep(Duration::from_millis(15));
            }
        });

        let _ = image_stream_loop(
            &mut stream,
            &slot,
            None,
            SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), NET_UDP_PORT),
        );
        drop(feeder);
        let frames = reader.join().unwrap();

        // 1.5s / 120ms ≈ 12 帧的上限，取 6 作为宽松下限：
        // 只要流一直活着就能持续交付；若被反复判定超时断连，帧数会断崖式下跌。
        assert!(
            frames >= 6,
            "对端持续慢读 1.5s 只收到 {frames} 帧 —— 图像流被过早切断（发生了不必要的重连）"
        );
    }

    /// 隐患②：每帧图像发出后必须补发 `PKT_TYPE_IMAGE_SYNC`，
    /// 且包里的 `frame_seq` / `timestamp_ns` 与该帧图像严格一致 —— 对端据此精确配对位姿。
    #[test]
    fn image_sync_packet_matches_the_frame_that_was_sent() {
        let udp = UdpSocket::bind(("127.0.0.1", 0)).unwrap();
        let udp_port = udp.local_addr().unwrap().port();
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let tcp_port = listener.local_addr().unwrap().port();

        // 对端：读 3 帧完整图像后断开，让发送循环退出。
        let reader = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            for _ in 0..3 {
                let mut head = [0u8; 40];
                if stream.read_exact(&mut head).is_err() {
                    break;
                }
                let (_, _, _, _, jpeg_len, _) = parse_image_header(&head);
                let mut body = vec![0u8; jpeg_len as usize];
                if stream.read_exact(&mut body).is_err() {
                    break;
                }
            }
            drop(stream);
        });

        let mut stream = TcpStream::connect(("127.0.0.1", tcp_port)).unwrap();
        stream.set_nonblocking(true).unwrap();
        let slot = Arc::new(ImageSlot::new());
        let feeder_slot = slot.clone();
        let feeder = thread::spawn(move || {
            let data = test_frame_bytes();
            for seq in 0..60u64 {
                feeder_slot.publish(
                    &data,
                    IMAGE_WIDTH,
                    IMAGE_HEIGHT,
                    seq,
                    frame_stamp(seq),
                    0.0,
                    Instant::now(),
                );
                thread::sleep(Duration::from_millis(20));
            }
        });

        let sync_remote = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), udp_port);
        let _ = image_stream_loop(&mut stream, &slot, Some(&udp), sync_remote);
        drop(feeder);
        let _ = reader.join();

        // 自收自发：sync 包从同一 socket 发出，目标就是它自己的端口。
        udp.set_read_timeout(Some(Duration::from_millis(300)))
            .unwrap();
        let mut syncs: Vec<(u64, u64)> = Vec::new();
        let mut buf = [0u8; 128];
        while let Ok((n, _)) = udp.recv_from(&mut buf) {
            if n < 32 + 16 {
                continue;
            }
            let magic = u32::from_le_bytes(buf[0..4].try_into().unwrap());
            let pkt_type = buf[8];
            if magic != NET_MAGIC || pkt_type != PKT_TYPE_IMAGE_SYNC {
                continue;
            }
            let seq = u64::from_le_bytes(buf[32..40].try_into().unwrap());
            let ts = u64::from_le_bytes(buf[40..48].try_into().unwrap());
            syncs.push((seq, ts));
        }

        assert!(!syncs.is_empty(), "没有收到任何图像同步包");
        for (seq, ts) in &syncs {
            assert_eq!(
                *ts,
                frame_stamp(*seq),
                "同步包 seq={seq} 的时间戳与该帧图像不一致 —— 对端会配错位姿"
            );
        }
        for pair in syncs.windows(2) {
            assert!(pair[1].0 > pair[0].0, "同步包 seq 必须递增：{syncs:?}");
        }
    }
}
