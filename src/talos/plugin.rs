//! TalosPlugin：把 Talos 的全部能力打包成一个 Bevy 插件并注册进调度表。
//! 【教学】本文件承担三件事：
//! 1. **装配**：`TalosPlugin::build` 里按环境变量建好 IPC 通道，注册离屏捕获插件
//!    （`TalosCapturePlugin`），并把心跳/真值/订阅处理等系统挂到 `Last` 阶段。
//! 2. **原子开关门控**：`SubscribeAutoAim`（全局 `AtomicBool`）决定"是否接收视觉程序
//!    回传的自瞄指令"：只有置位时 `process_subscription` 才运行——门控发生在系统级
//!    （`.run_if`），不是函数内部 if。
//! 3. **坐标对齐**：`M_ALIGN_MAT3` 是 Bevy(Y 轴向上) → ROS(Z 轴向上) 的旋转矩阵，
//!    凡是要发给外部视觉程序的位姿/坐标都必须先经 `to_ros*` 转换。
//! 调度阶段：本项目把周期系统放在 `Last`（每帧最末），确保拿到的是本帧最新位姿。

use crate::capture::driver::{CaptureConfig, CapturedFrameKind};
use crate::capture::{IMAGE_HEIGHT, IMAGE_WIDTH};
use crate::components::{
    Controlled, InfantryChassis, InfantryGimbal, InfantryLaunchOffset, SubscribeAutoAim,
};
use crate::config::SimulationConfig;
use crate::talos::ipc::{TalosIpc, TalosIpcSubscriber};
use crate::systems::{GimbalAimTarget, GimbalAimTracker, projectile_launch};
use crate::talos::capture::{
    TalosCaptureContext, TalosCapturePlugin, TalosFrameStamp, advance_talos_frame_stamp,
    publish_talos_runtime_state_system,
};
use bevy::ecs::system::RunSystemOnce; // 提供 `World::run_system_once`（手动跑一次系统）
use bevy::prelude::*;
use bevy::render::render_resource::TextureFormat; // 离屏纹理像素格式
use std::sync::atomic::{AtomicBool, Ordering}; // 原子布尔 + 内存序
use std::sync::{Arc, Mutex}; // 跨线程共享所有权的发布端
use talos_ipc::*; // PoseIndex、GimbalCmd、各消息结构体等

// `#[derive(Resource)]`：把结构体注册成 Bevy 全局资源，系统参数里写 `Res<...>` 即可取用。
// 这里包一层 `Arc<Mutex<...>>`：订阅端要跨线程/跨系统共享，且会被不同系统并发读写。
#[derive(Resource)]
pub struct TalosSubscriberRes(pub Arc<Mutex<TalosIpcSubscriber>>);

// Newtype（单字段包装）模式：`Deref/DerefMut` 派生让 `TalosEnabled` 直接透传
// 内部 `AtomicBool` 的方法（如 `.load()`），无需写 `.0.load()`。
#[derive(Resource, Deref, DerefMut)]
pub struct TalosEnabled(pub AtomicBool);// 原子布尔值，用于控制是否接收视觉程序的自瞄指令。

/// 【调试·临时】自瞄指令到达率统计。用于判断云台"卡顿"出在**指令供应**还是**执行端**。
/// 确认结论后，删除本资源、`log_cmd_rate` 系统及其注册即可。
#[derive(Resource, Default)]
pub struct TalosCmdStats {
    /// 本统计窗口内 `process_subscription` 被调度的次数。
    /// 该系统仅在自瞄开启时运行，所以它 = "本窗口内仿真**期望**消费指令的帧数"。
    frames: u64,
    /// 本窗口内收到的**新**指令条数（靠指纹比对去重，见下）。
    new_cmds: u64,
    /// 上一条指令的指纹；相同即视为"槽位没更新、重复读到的同一条旧指令"。
    last_cmd_key: Option<(u64, [u32; 3], u8)>,
    /// 最近一次收到的指令（供日志展示，确认数据确实在变）。
    latest_cmd: Option<GimbalCmd>,
    /// 距下次打印累计的时长（秒）。
    window_secs: f32,
}

/// 自动瞄准开火门：`fire_advice` 是“允许开火电平”，不是单发脉冲。
/// 设计目标：让自动开火和手动按住空格尽量一致——
/// 只要 `fire_advice == 1`，每帧都触发 `projectile_launch`；
/// 实际射频由 `projectile_launch` 的 `ProjectileCooldown` 限制，当前 0.05s = 20Hz。
/// 额外加一个轻量稳定确认：连续 N 帧 `fire_advice=1` 才真正开火，
/// 避免云台还在追目标时提前开火导致“连发但不准”。
/// 看门狗只用于视觉端彻底停更后停火，避免 IPC 残留 fire=1 无限乱打。
#[derive(Default)]
struct AutoAimFireGate {
    last_new_cmd_age: f32,     // 上一条新指令的年龄（秒）。
    fire_confirm_count: u32,   // 连续 N 帧 `fire_advice=1` 才允许开火。
}

/// 连续多少帧 `fire_advice=1` 才允许开火。3 帧在 60FPS 下约 50ms，
/// 在 250Hz Talos 输出下更短；只过滤明显不稳定，不显著降低射频。
const AUTO_AIM_FIRE_CONFIRM_FRAMES: u32 = 2;

/// 自动瞄准指令看门狗（秒）。视觉端彻底停更超过该时间后停止自动开火。
/// 这不是正常射频限制，只是防止进程崩了以后残留 fire=1 无限开火。
/// ⚠ 这个值必须**远大于正常指令间隔**，否则看门狗会误杀正常指令：
/// 判据是 `last_new_cmd_age <= 本值`，而 `age` 只在收到**新**指令的那一帧才归零。
/// 视觉端实测 20~30 条/秒（间隔 33~50 ms），若本值设成 0.0，就只有"刚收到新指令那一帧"
/// 才算 alive；帧率高于指令率时其余帧全是 false，而开火要求连续
/// `AUTO_AIM_FIRE_CONFIRM_FRAMES` 帧都 alive —— 永远凑不满，自瞄就再也不开火了。
/// 取 0.3 s：正常指令（≤50 ms 间隔）稳稳通过，视觉端真崩了则 0.3 s 后停火。
const AUTO_AIM_CMD_STALE_TIMEOUT: f32 = 0.2;

/// 捕获插件配置：分辨率与视场角（fov）。
pub struct TalosPluginConfig {
    pub width: u32,
    pub height: u32,
    pub fov_y: f32, //fov_y 视场角（弧度）
    pub texture_format: TextureFormat,// 纹理像素格式（Rgba8UnormSrgb: 离屏捕获）
}

impl Default for TalosPluginConfig {
    fn default() -> Self {
        let config = SimulationConfig::default();
        Self {
            width: IMAGE_WIDTH,
            height: IMAGE_HEIGHT,
            // 配置里存的是度，这里转弧度：`to_radians()`（Bevy 三角函数一律用弧度）。
            fov_y: config.camera.fov.to_radians(),
            texture_format: TextureFormat::Rgba8UnormSrgb,
        }
    }
}

// 插件本体：`#[derive(Default)]` 让它能用 `TalosPlugin::default()` 无参构造
// （main.rs 里就是这么加的）。字段 `config` 允许外部覆盖默认分辨率/视场角。
#[derive(Default)]
pub struct TalosPlugin {
    pub config: TalosPluginConfig,
}

impl Plugin for TalosPlugin {
    fn build(&self, app: &mut App) {
        // 【修改】原来这里直接 ShmPublisher::create() + ShmSubscriber::connect()（仅同机）。
        // 现在改为 TalosIpc::new()：按环境变量 TALOS_IPC=net|shm（默认 net）运行时选择
        // 网络转发或原共享内存，两种模式走同一个分发封装，下游系统代码无需感知。
        // `match` 解构 Result：失败就记错误日志并 `return`（插件装配中止，但不 panic）。
        let ipc = match TalosIpc::new() {
            // ok 成功成功返回 IPC 实例，失败返回错误。
            Ok(ipc) => ipc,
            // err 错误返回错误信息，插件装配中止。
            Err(e) => {
                error!("cannot create talos ipc: {}", e);
                return;
            }
        };

        // 把发布端塞进 `Arc<Mutex<...>>`：捕获系统、心跳系统、真值系统都要用，Mutex 用共享所有权 + 互斥锁保证同一时刻只有一个线程发数据。
        // Arc::new()：创建一个新 Arc(Arc是智能指针，用于跨线程共享所有权的)，初始引用计数为 1。
        let publisher = Arc::new(Mutex::new(ipc.publisher));

        // 图像格式走 BGR8（3 通道，OpenCV 原生顺序），分辨率取自插件配置。
        let capture_config = CaptureConfig {
            width: self.config.width,  // 离屏捕获宽度
            height: self.config.height, // 离屏捕获高度
            texture_format: self.config.texture_format, // 纹理像素格式（Rgba8UnormSrgb: 离屏捕获）
            frame_kind: CapturedFrameKind::Bgr8, // 离屏捕获帧格式（Bgr8: 3 字节/像素，OpenCV 原生顺序）
        };

        // 捕获上下文：发布端句柄 + 视场角（弧度），随捕获插件一起注入。
        let capture_context = TalosCaptureContext {
            publisher: publisher.clone(), // `.clone()` 只增引用计数，不拷贝底层数据
            fov_y: self.config.fov_y, //fov_y 视场角（弧度）
            // 取"图像流是否连上"的存活句柄：Net 模式随后台线程实时变化，Shm 模式恒真。
            // 断线时 `captured` 据此跳过 GPU 抓图，省掉每帧约 6.2MB 的无谓读回。
            image_stream_connected: publisher.lock().unwrap().image_stream_connected_handle(),
        };

        // 帧序号/时间戳资源：每帧在 Last 阶段递增（见 capture.rs）。
        app.init_resource::<TalosFrameStamp>();

        // 这一行才是真正注册离屏捕获管线的地方（捕获相机、渲染目标、提取位姿等）。
        app.add_plugins(TalosCapturePlugin {
            config: capture_config, // 捕获配置
            context: capture_context, // 捕获上下文
        });

        // 订阅端可用时注册为资源；不可用（对端未起）时只发不收。some() 检查是否为 Some。
        // `ipc.subscriber` 是 `Option<TalosIpcSubscriber>`，`if let Some(subscriber) = ipc.subscriber` 检查是否为 Some。
        if let Some(subscriber) = ipc.subscriber {
            // 如果订阅端可用，注册为资源。并打印日志。
            // `info!("talos subscriber ready")`：打印日志，提示订阅端已就绪。
            info!("talos subscriber ready");
            // TalosSubscriberRes 是订阅端资源，用于在系统中访问订阅端。
            app.insert_resource(TalosSubscriberRes(Arc::new(Mutex::new(subscriber))));
        } else {
            info!("talos subscriber not available");
        }

        // 总开关：初值 true（但真正是否回传自瞄指令由 SubscribeAutoAim 另行门控）。
        app.insert_resource(TalosEnabled(AtomicBool::new(true)));
        // `Last` = 每帧最末阶段。先递增帧号/时间戳，再发心跳（保证心跳带最新时间）。
        // `advance_talos_frame_stamp`：递增帧号/时间戳，单位 ns。
        // `heartbeat_system`：发送心跳，单位 ns。
        app.add_systems(Last, (advance_talos_frame_stamp, heartbeat_system));
        // `.after(...)` 显式排序：运行状态要在帧号更新之后发出，才能带上正确时间戳。
        app.add_systems(
            Last,//Last 阶段(表示每帧最末阶段)。
            // `publish_talos_runtime_state_system`：发布运行状态，单位 ns。
            // `after(advance_talos_frame_stamp)`：在递增帧号/时间戳之后运行，确保时间戳正确。
            publish_talos_runtime_state_system.after(advance_talos_frame_stamp),
        );
        // 真值又排在运行状态之后，形成 advance → runtime_state → ground_truth 的链。
        app.add_systems(
            Last,//Last 阶段(表示每帧最末阶段)。
            // ground_truth_system 是发布真值的系统，单位 ns。
            crate::talos::ground_truth::publish_ground_truth_system
                .after(publish_talos_runtime_state_system),
        );
        // 【原子开关门控】`SubscribeAutoAim` 是全局 `AtomicBool`：
        // `.run_if(...)` 每帧先查它的值，只有为 true 才运行 process_subscription，
        // 否则整条"接收视觉指令并驱动云台/开火"的链路被跳过——零开销的门控。
        // `Ordering::Acquire` 是内存序：保证读到该标志后，能看见写入方在置位前的所有写入。
        // 必须放在 PreUpdate：先拿到最新视觉目标，再让本帧 gimbal_pid_controls 追踪，
        // 否则目标比云台控制晚一帧，移动目标会明显慢半拍。
        app.add_systems(
            PreUpdate,
            process_subscription
                .run_if(|enabled: Res<SubscribeAutoAim>| enabled.load(Ordering::Acquire)),
        );

        // 【调试·临时】指令到达率统计：每秒打印一次"新指令/s vs 帧/s"。
        // 用于确认云台卡顿到底出在指令供应还是执行端；确认后连同上面两项一起删除。
        app.init_resource::<TalosCmdStats>();
        app.add_systems(PreUpdate, log_cmd_rate.after(process_subscription));
    }
}

/// 每帧（仅在自瞄订阅开启时）拉取视觉程序回传的云台指令，驱动本机云台追踪并择机开火。
fn process_subscription(
    // `Option<Res<...>>`：订阅端可能不存在（对端未起），存在才处理。
    context: Option<Res<TalosSubscriberRes>>,
    // `Commands`：延迟命令队列——这里排队的改动在系统结束后的 apply 阶段才生效。
    mut commands: Commands,
    // 【调试·临时】指令到达率统计。
    mut stats: ResMut<TalosCmdStats>,
    // 自动开火新鲜指令门 + 独立限速：`Local` 状态只属于本 system，跨帧保留。
    mut fire_gate: Local<AutoAimFireGate>,
    time: Res<Time>,
    // `Single<数据, 过滤器>`：等价于"必须恰好命中一个实体"的 Query，命中 0 或多个会
    // 报错跳过。过滤器四件套锁定"本机受控、纯云台实体"：
    // With 要求挂有该组件，Without 要求没有（云台实体不带底盘/发射口组件，以此区分）。
    gimbal: Single<
        // `&GlobalTransform` 只读：诊断用。
        // 诊断必须用**世界**变换：发给视觉端的是世界朝向，而 `Transform` 只是相对车体的局部量。
        (Entity, Option<&mut GimbalAimTracker>, &GlobalTransform),
        (
            With<Controlled>,// 本机受控
            With<InfantryGimbal>,// 纯云台实体
            Without<InfantryChassis>,// 不带底盘组件
            Without<InfantryLaunchOffset>,// 不带发射口组件
        ),
    >,
    // 【诊断】枪口节点的**局部**变换（相对云台）。
    // 为什么诊断需要它：发给视觉端的 Gimbal 位姿**不是云台节点自身的朝向**，
    // 而是"炮口指向"——`云台世界朝向 × 枪口局部旋转 × 绕 Z +90°`
    // （见 `capture.rs::captured_pose_data`）。两者差一个固定的安装偏移，
    // 所以拿云台自身 yaw 去和视觉端读到的 `gimbal_yaw` 比较是**两个不同的量**。
    // 这里按同一口径重算，`err_total` 才能和视觉日志的 `yaw_err` 对得上。
    muzzle_local: Option<Single<&Transform, (With<InfantryLaunchOffset>, With<Controlled>)>>,
    // 【诊断·临时】0.25s 节流计时器：把"跟随滞后"拆成 transit / 低通 / PID 三段。
    mut diag_timer: Local<f32>,
) {
    // 【调试·临时】本系统仅在自瞄开启时被调度，故每加一次 = 一帧"应该消费指令"的机会。
    stats.frames += 1;

    // 指令看门狗计时：视觉端停更时最终停火；正常 fire_advice=1 不影响每帧开火。
    fire_gate.last_new_cmd_age += time.delta_secs();
    // 距上一条**新**指令的间隔（秒）。必须在下面"新指令清零"之前取，否则拿到的是 0。
    // 这个值才是估目标角速度该用的 dt——帧距只有 ~4ms，会把速度放大约 20 倍。
    let cmd_interval = fire_gate.last_new_cmd_age;

    // 捕获上下文
    let Some(ctx) = context else {
        return;
    };
    let (gimbal_entity, tracker, gimbal_global) = gimbal.into_inner(); // Single 取内部元组

    // `recv_gimbal_cmd` 返回 Option：本帧没收到新指令就不做任何事。
    // ⚠ 注意：网络/共享内存订阅端返回的是"槽位里最近一条指令"，槽位没更新时会**重复返回同一条**，
    // 所以下面不靠"返回 Some"计数，而是对指令做指纹比对，只有指纹变化才算一条**新**指令。
    let Some(cmd) = recv_gimbal_cmd(&ctx) else {
        return;
    };

    // 【调试·临时】指令指纹 = 出解算时刻 + 载荷比特。视觉端出一次新解算 → 指纹必变；
    // 槽位没更新 → 指纹不变、不计入。用 `to_bits` 比对是为了避开浮点 NaN 比较问题。
    let cmd_key = (
        cmd.timestamp_ns,
        [
            cmd.yaw_deg.to_bits(), 
            cmd.pitch_deg.to_bits(),
            cmd.distance_m.to_bits(),
        ],
        cmd.fire_advice,
    );
    // ⚠ 这里的 `is_new_cmd` 必须和统计口径**用同一个指纹**，否则会出现一个很隐蔽的
    // "只喂了 1/7 指令"问题（2026-11-20 实测定位）：
    //   统计只看指纹 → 报告"新指令 120/s"（yaw 每帧都在变）；
    //   而原先的 `is_new_cmd` 只比对 `timestamp_ns` → 若视觉端的 timestamp 更新率
    //   远低于 yaw 的更新率（实测如此），则绝大多数内容已变的指令被判成"重复"，
    //   `retarget_*` 也就不执行 —— 前馈 EMA 与设定值低通**只在 ~15Hz 上被喂样本**。
    //   后果：一级低通的等效时间常数被放大 7~8 倍（两个独立量都反推到这个倍数）——
    //   前馈滞后 ~250ms、拐点设定值落后 0.07~0.09 rad，全部由此而来，与视觉端无关。
    let is_new_cmd = stats.last_cmd_key != Some(cmd_key);
    if is_new_cmd {
        stats.last_cmd_key = Some(cmd_key);
        stats.new_cmds += 1;
        // 新指令：重置间隔计时（`cmd_interval` 就是它，见函数开头）。
        fire_gate.last_new_cmd_age = 0.0;
    }
    stats.latest_cmd = Some(cmd);

    // 指令是否有效：年龄 <= 最大超时时间。
    let cmd_is_alive = fire_gate.last_new_cmd_age <= AUTO_AIM_CMD_STALE_TIMEOUT;

    // `distance_m == -1.0` 是解算器"No solution"的哨兵值（单位米）：
    // 移除跟踪目标，让 PID 云台闭环停下（见 main.rs 里 gimbal_pid_controls 的门控）。
    // 解算器"No solution"哨兵用负数表示（约定为 -1.0）。用 `< 0.0` 比精确 `== -1.0`
    // 更稳健，能兼容任何负哨兵值（浮点精确比较本身脆弱，且将来换解算器可能改哨兵）。
    if cmd.distance_m < 0.0 {
        fire_gate.fire_confirm_count = 0;
        commands.entity(gimbal_entity).remove::<GimbalAimTracker>();
        return;
    }
    // 解算器给出开火建议（1 = 开火）：延迟执行一次发射系统（子弹生成在 PostUpdate）。
    // 与手动空格路径一致：每帧都尝试触发，实际 20Hz 由 projectile_launch 的冷却限制。
    // 但加入轻量稳定确认：连续几帧 fire_advice=1 才开火，避免云台还在追目标时早射。
    if cmd.fire_advice == 1 && cmd_is_alive {
        fire_gate.fire_confirm_count += 1;
    } else {
        fire_gate.fire_confirm_count = 0;
    }

    if cmd.fire_advice == 1 && cmd_is_alive 
    && fire_gate.fire_confirm_count >= AUTO_AIM_FIRE_CONFIRM_FRAMES
    {
        commands.queue(|w: &mut World| {
            // 受控实体暂态不唯一（如 Tab 切车瞬间）时，`Single<With<Controlled>>` 取不到
            // 唯一实体会返回 `Err`，这里降级为告警而非 `unwrap` panic，避免崩溃循环。
            if let Err(e) = w.run_system_once(projectile_launch) {
                warn!("自瞄发射系统执行失败（受控实体暂态不唯一？）: {e}");
            }
        });
    }

    // ── 【诊断·临时】云台跟随滞后分解（每 0.25s 一条）─────────────────────
    // 判读方法（稳态、匀速目标）：
    //   err_lpf   = ref − set  → 设定值低通造成的滞后（目标：压到 ≤0.01 rad）
    //   err_pid   = set − act  → PID + 电机模型的跟踪误差
    //   err_total = ref − act  → 视觉参考与云台实际的差（注意：act 是**本帧**仿真值，
    //                            视觉日志里的 gimbal_yaw 若走回传，还会额外含回传延迟）
    //   transit                = 视觉出解算 → 仿真器收到，单程延迟（同机应 <2ms）
    // 删掉本段不影响任何控制逻辑。
    // `Local<T>` 实现了 `Deref<Target = T>`，所以用 `*diag_timer` 读写内部值。
    *diag_timer += time.delta_secs();
    if *diag_timer >= 0.25 {
        *diag_timer = 0.0;
        // Unix 纪元纳秒：与视觉端 `WeaponCommand.timestamp_ns` 同一时钟源。
        // 取不到系统时间（极端情况）就记 0，不让诊断把主流程搞崩。
        let now_ns = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0);
        // 【单位归一】字段名叫 `timestamp_ns`，但**不能假定对端真按纳秒填**。
        // 2026-11-20 实测：视觉端填的是 **Unix 秒**（≈1.8e9），于是 `(now_ns - ts)/1e6`
        // 恒等于 ≈1.795e12 ms（56 年），而且被 f32 精度吞掉变化量，这个诊断一直是废数。
        // 这里按量级反推单位，以后对端改不改都不用再动这段：
        //   1.8e18=ns / 1.8e15=µs / 1.8e12=ms / 1.8e9=s（阈值取相邻两档的几何中点再放宽）。
        let cmd_ts_ns = match cmd.timestamp_ns {
            0 => 0,
            t if t < 100_000_000_000 => t.saturating_mul(1_000_000_000), // 秒 → 纳秒
            t if t < 100_000_000_000_000 => t.saturating_mul(1_000_000), // 毫秒 → 纳秒
            t if t < 100_000_000_000_000_000 => t.saturating_mul(1_000), // 微秒 → 纳秒
            t => t,                                                     // 已是纳秒
        };
        // 单程延迟 = 视觉出解算 → 本机收到。两机对时正常时误差在几毫秒内；
        // 若这个数稳定在数十/上百毫秒，说明**指令回传链路**有积压（服务器/客户端任一侧）。
        let transit_ms = if cmd_ts_ns != 0 && now_ns > cmd_ts_ns {
            (now_ns - cmd_ts_ns) as f32 / 1.0e6
        } else {
            0.0
        };
        let ref_yaw = cmd.yaw_deg.to_radians();
        // 【口径修正】`act` 必须等于"视觉端收到的那个量"：
        // 发布的是炮口指向 `云台 × 枪口局部旋转 × 绕 Z +90°`，再转到 ROS 系；
        // 而云台节点自身的 yaw 与之相差一个固定安装偏移。
        // 之前用云台自身 yaw，导致 err_total 和视觉日志的 yaw_err 不可比（差一个常值）。
        let act_yaw = match muzzle_local.as_ref() {
            Some(m) => {
                let aim = gimbal_global.rotation()
                    * m.rotation
                    * Quat::from_euler(EulerRot::ZYX, 0.0, 0.0, std::f32::consts::FRAC_PI_2);
                // ROS 系是 Z-up，yaw 就是绕 Z 的角；`EulerRot::ZYX` 的第一个分量即 yaw。
                let (yaw, _, _) = to_ros_quat(aim).to_euler(EulerRot::ZYX);
                yaw
            }
            // 退化：拿不到枪口节点就仍用云台自身世界 yaw（口径不一致，但不至于没数）。
            None => to_ros_quat(gimbal_global.rotation()).to_euler(EulerRot::ZYX).0,
        };
        let (set_yaw, ff_yaw, tau_ff, lag) = match tracker.as_ref() {
            Some(t) => {
                let (tau, lag) = t.debug_lpf();
                (t.target().yaw, t.target_rate().x, tau, lag)
            }
            None => (f32::NAN, 0.0, 0.0, 0.0),
        };
        // `tff` = 前馈低通时间常数，`lag` = 设定值落后参考角多少。
        // 两者必须自洽：`lag` ≈ `tff × 真实角速度`。若 `lag` 比该乘积大数倍，
        // 说明低通的实际调用频率远低于指令到达频率。
        info!(
            "[gimbal_diag] transit={transit_ms:.2}ms ref={ref_yaw:+.4} set={set_yaw:+.4} \
             act={act_yaw:+.4} ff={ff_yaw:+.3} tff={:.1}ms lag={:+.1}mrad \
             | err_lpf={:+.4} err_pid={:+.4} err_total={:+.4}",
            tau_ff * 1.0e3,
            lag * 1.0e3,
            ref_yaw - set_yaw,
            set_yaw - act_yaw,
            ref_yaw - act_yaw
        );
    }

    // 角度转成本机目标：`-cmd.pitch_deg` 取负是坐标/正方向约定差异（视觉 pitch 朝上为正，
    // 本项目云台俯仰约定相反），故在此翻转符号。yaw 单位度，内部转为弧度。
    let target = GimbalAimTarget::from_solver_degrees(cmd.yaw_deg, -cmd.pitch_deg);
    match tracker {
        // 已有追踪器 + **新**指令 → 热切换目标，并把真实指令间隔传进去估目标角速度。
        // 必须"仅新指令才 retarget"，原因有两个（都实测过）：
        // ① IPC 槽位没更新时会重复返回同一条旧指令，每帧 retarget 会把 tracker 的
        //    target_age 每帧清零 → 稀指令期间的外推补间永远生效不了，云台只能阶跃跟随；
        // ② 用帧距（~4ms）除指令间累积位移，会把目标角速度放大约 20 倍，前馈直接打满，
        //    每条新指令都踢云台一脚——这就是"卡卡"感的直接来源。
        Some(mut tracker) if is_new_cmd => {
            // 【角加速度前馈】视觉端在 `_pad[9..11]` 用 i16 定点给了 `d²yaw/dt²`。
            // 只在 bit1 置位时更新；没置位就清零，避免上一条的旧值残留成常驻偏置。
            // 为什么不由仿真端自己差分估：α 的噪声会被放大 1/dt²（20Hz 下 400 倍），
            // 实测这条路完全不可用（0.004 与 0.006 表现一模一样，全程顶在限幅上）。
            tracker.set_accel_feedforward(
                if cmd.has_accel_feedforward() {
                    cmd.yaw_acc_ff()
                } else {
                    0.0
                },
                // pitch 的 α 协议暂未提供（`_pad` 只剩 2 字节），恒 0。
                0.0,
            );
            // 视觉端在 `_pad` 里给了前馈角速度 → 直接采纳，零差分延迟、零差分噪声；
            // 没给（旧视觉端，整段为 0）→ 退回"连续指令差分估角速度"的旧路径。
            if cmd.has_rate_feedforward() {
                // 【符号约定】`target.pitch` 来自 `from_solver_degrees(.., -cmd.pitch_deg)`，
                // 即视觉的 pitch 正方向与本项目云台相反；所以视觉给的 `pitch_rate_ff`
                // 也必须同样取负，否则俯仰前馈方向反、越跟越偏。yaw 两套约定同向，不用翻。
                tracker.retarget_with_rate_and_ff(
                    target,
                    cmd_interval,
                    cmd.yaw_rate_ff(),
                    -cmd.pitch_rate_ff(),
                );
            } else {
                // 新指令：热切换目标，并把真实指令间隔传进去估目标角速度。
                tracker.retarget_with_rate(target, cmd_interval);
            }
        }
        // 旧指令重复返回：不动追踪器，让 target_age 自然增长，由控制环做外推补间。
        Some(_) => {}
        // 首次收到指令 → 新建追踪器并挂到云台实体上。
        None => {
            commands
                .entity(gimbal_entity)
                .insert(GimbalAimTracker::new(target));
        }
    }
}

/// 【调试·临时】每秒打印一次自瞄指令到达率，用于判断"卡顿"出在**指令供应**还是**执行端**。
/// 判读方法：
/// - `新指令/s` 明显低于 `帧/s`（例如 帧 100/s、指令 20/s）→ **视觉端出指令慢**，云台只能"走走停停"；
/// - 两者接近（每帧都有新指令）→ 指令供应充足，卡顿不在这一环，要往 PID 之前的链路找；
/// - `帧/s` 本身很低 → 自瞄开启时被门控的帧本来就不多，瓶颈在功能开关或帧率。
/// 确认结论后，删除本系统、`TalosCmdStats` 资源及注册即可。
fn log_cmd_rate(time: Res<Time>, mut stats: ResMut<TalosCmdStats>) {
    stats.window_secs += time.delta_secs();
    if stats.window_secs < 1.0 {
        return; // 不够一秒，继续累计
    }
    let secs = stats.window_secs;
    stats.window_secs = 0.0;
    // 取走并清零本窗口计数（下一窗口重新累计）。
    let frames = std::mem::take(&mut stats.frames);
    let new_cmds = std::mem::take(&mut stats.new_cmds);

    if frames == 0 {
        info!("auto-aim cmd rate: 本窗口自瞄未开启（process_subscription 0 帧被调度）");
        return;
    }

    let frames_hz = frames as f32 / secs;
    let cmds_hz = new_cmds as f32 / secs;
    // 新鲜度 = 多少比例的帧拿到了**新**指令；100% 表示每帧都有新解算结果。
    let fresh_pct = new_cmds as f32 / frames as f32 * 100.0;

    match stats.latest_cmd {
        Some(cmd) => info!(
            "auto-aim cmd rate: 新指令 {cmds_hz:.1}/s | 帧 {frames_hz:.1}/s | 每帧新鲜度 {fresh_pct:.0}% \
             | 最近 yaw={:.2} pitch={:.2} dist={:.3} fire={}",
            cmd.yaw_deg, cmd.pitch_deg, cmd.distance_m, cmd.fire_advice
        ),
        None => info!(
            "auto-aim cmd rate: 新指令 {cmds_hz:.1}/s | 帧 {frames_hz:.1}/s | 每帧新鲜度 {fresh_pct:.0}% \
             | 尚未收到任何指令（订阅端槽位为空）"
        ),
    }
}

/// 每帧发一次心跳（网络模式按阈值补发；共享内存模式刷新 header 时间戳）。
fn heartbeat_system(context: Option<Res<TalosCaptureContext>>) {
    if let Some(ctx) = context {
        if let Ok(mut publisher) = ctx.publisher.lock() {
            publisher.update_heartbeat();
        }
    }
}

/// 便捷封装：加锁发布端后发一个位姿（参数语义同 `TalosIpcPublisher::publish_pose`，
/// 注意坐标须已由 `to_ros*` 转到 ROS 坐标系，position 单位米、quaternion 为 `[w,x,y,z]`）。
pub fn publish_pose(
    context: &TalosCaptureContext,
    index: PoseIndex,
    position: [f32; 3],
    quaternion: [f32; 4],
    frame_seq: u64,
    timestamp_ns: u64,
) {
    // `lock()` 失败说明持锁线程 panic 过，这里静默跳过（不让发布端崩掉整个仿真）。
    if let Ok(mut publisher) = context.publisher.lock() {
        publisher.publish_pose(index, position, quaternion, frame_seq, timestamp_ns);
    }
}

/// 便捷封装：从订阅端资源里取最近一次云台指令（跨 `Mutex` 加锁访问）。
pub fn recv_gimbal_cmd(subscriber: &TalosSubscriberRes) -> Option<GimbalCmd> {
    subscriber.0.lock().ok()?.recv_gimbal_cmd()
}

/// 坐标对齐矩阵 `M`：把 **Bevy 坐标系**（Y 轴向上，右手系，-Z 朝前）下的向量
/// 变换到 **ROS 坐标系**（Z 轴向上，X 朝前，Y 朝左）。
/// `Mat3::from_cols(c0, c1, c2)` 按**列**填矩阵，即 `M[列号][行号]`。本矩阵展开为：
/// 于是任意向量 `(x, y, z)` 在 Bevy→ROS 下的映射为 **`(-z, -x, y)`**，逐轴对应关系：
/// - Bevy 的 Y 轴（上）→ ROS 的 Z 轴（上）；
/// - Bevy 的 -Z 方向（前）→ ROS 的 +X（前）；Bevy 的 +X（右）→ ROS 的 -Y（即朝右）。
/// ⚠ 凡是要发给外部视觉程序的位姿/坐标（位置、朝向、角速度、真值……）都必须先经
/// 本矩阵转换；项目中凡涉及位姿/坐标之处均会注明此对齐矩阵。
pub const M_ALIGN_MAT3: Mat3 = Mat3::from_cols(
    Vec3::new(0.0, -1.0, 0.0), // M[0,0], M[1,0], M[2,0]
    Vec3::new(0.0, 0.0, 1.0),  // M[0,1], M[1,1], M[2,1]
    Vec3::new(-1.0, 0.0, 0.0), // M[0,2], M[1,2], M[2,2]
);

/// 把整个 Bevy `Transform`（位置 + 旋转）转到 ROS 坐标系。
/// `#[inline]`：建议编译器内联展开（函数体很短，避免调用开销；是**建议**非强制）。
#[inline]
pub fn to_ros(bevy_transform: Transform) -> Transform {
    let new_rotation = to_ros_quat(bevy_transform.rotation);
    let new_translation = to_ros_translation(bevy_transform.translation);
    // `with_rotation`：链式构造——先由平移建 Transform，再补上旋转（Bevy 惯用写法）。
    Transform::from_translation(new_translation).with_rotation(new_rotation)
}

/// 平移向量 Bevy→ROS：直接左乘对齐矩阵 `M`。
/// 单位沿用输入（本项目世界坐标单位是**米**），此处只做轴重排/符号翻转，不改变尺度。
pub fn to_ros_translation(vec3: Vec3) -> Vec3 {
    let align_rot_mat = M_ALIGN_MAT3;   // 对齐旋转矩阵
    // 直接左乘对齐矩阵，即可得到 ROS 坐标系下的向量。
    let new_translation = align_rot_mat * vec3;
    // 单位沿用输入（本项目世界坐标单位是**米**），此处只做轴重排/符号翻转，不改变尺度。
    new_translation
}

/// 四元数（旋转）Bevy→ROS：`A * q * A⁻¹`（A 为由 `M` 生成的旋转四元数）。
/// 这是"换基"公式——把同一个物理旋转在另一套坐标轴下重新表达：
/// 左乘 A 转到新轴，右乘 A⁻¹ 再把作用轴还原，净效果是坐标轴整体转了 M。
pub fn to_ros_quat(quat: Quat) -> Quat {
    let align_rot_mat = M_ALIGN_MAT3;   // 对齐旋转矩阵
    // `Quat::from_mat3`：由 3x3 旋转矩阵转出等价四元数；`.inverse()` 求逆（单位四元数即共轭）。
    let align_quat = Quat::from_mat3(&align_rot_mat);
    // 为什么是这个公式？因为 Bevy 的四元数是右手系，ROS 是左手系。
    // 所以需要先左乘对齐四元数，再右乘对齐四元数的逆，才能得到 ROS 坐标系下的四元数。（线性代数证明格式就是如果从一个坐标系旋转到另一个坐标系，需要先左乘旋转矩阵，再右乘旋转矩阵的逆。）
    // new_rotation： ROS 坐标系下的四元数
    let new_rotation = align_quat * quat * align_quat.inverse();
    // 单位沿用输入（本项目世界坐标单位是**四元数**），此处只做轴重排/符号翻转，不改变尺度。
    new_rotation
}
