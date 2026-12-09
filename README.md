<div align="center">

# 🧪 Daedalus

**RoboMaster 视觉算法验证模拟器**

*为算法而生的实验场，让自瞄在上场前就经历真实考验*

[![Rust](https://img.shields.io/badge/Rust-Stable-orange.svg?style=for-the-badge&logo=rust)](https://www.rust-lang.org/)
[![Bevy](https://img.shields.io/badge/Bevy-Engine-3A3A3A.svg?style=for-the-badge&logo=bevy)](https://bevyengine.org/)
[![ROS2](https://img.shields.io/badge/ROS2-Integrated-22314E.svg?style=for-the-badge&logo=ros)](https://www.ros.org/)

</div>

## 🚀 功能亮点

* 🎯 **全要素战场环境仿真**
  覆盖能量机关、前哨站、大/小装甲模块等 RoboMaster 核心视觉目标，提供高保真的外观与状态模拟。

* 🤖 **多机器人模型与行为**
  支持步兵（Infantry）与英雄（Hero）机器人的移动、底盘旋转、云台控制与弹丸发射。

* 🔄 **算法-数据-控制完整闭环**
  原生打通 **图像采集 → 目标标注 → ROS2/Talos 推理 → 云台反馈**，实现“看-算-打”全流程验证。

* ⚔️ **多主体动态对抗模拟**
  己方与多个假人独立控制，支持 Tab 键实时切换，真实构造遮挡、对抗与复杂战场场景。

* 🚀 **双通道实时通信接口**
    - **ROS2 原生集成**：直接发布图像、TF 与位姿话题，零成本接入现有自瞄系统
    - **Talos 零拷贝 IPC**：与 [talos](https://github.com/Blackjack200/talos) 通过共享内存通信，支持实时姿势发布与云台命令订阅

* ⚡️ **高性能实时渲染管线**
  基于 Bevy 引擎，支持 CPU/GPU 渲染，保证高帧率与严格的时间一致性。

---

## 🎨 功能覆盖与开发路线

### ✅ 已实现

#### 🏟️ 战场环境仿真

* **能量机关完整仿真** - 大/小能量机关的激活流程与视觉状态模拟
* **前哨站完整仿真** - 前哨站外观与装甲模块状态模拟
* **装甲模块建模与渲染** - 大、小装甲模块全部图案双色灯条显示

#### 🤖 机器人模型与行为

* **步兵机器人（Infantry）** - 移动、底盘旋转、云台控制、17mm弹丸发射
* **英雄机器人（Hero）** - 大装甲模块专属配置、移动与发射行为
* **物理动力学模拟** - 基于物理的移动、旋转与碰撞响应

#### 🔌 通信接口集成

* **ROS2 原生集成** - 发布 `/image_raw`、`/camera_info`、`/tf` 等话题，订阅 `/armor_solver/cmd_gimbal`
* **Talos 共享内存 IPC** - 与 C++ talos-cpp 零拷贝通信，发布 odom/gimbal/muzzle/camera 姿势，订阅云台控制命令

#### 📊 工具与接口

* **控制指令订阅** - 支持 ROS2 与 Talos 双通道控制指令接入
* **假人控制切换** - Tab 键实时切换活动假人，支持多机器人测试场景

#### ⚡️ 渲染与性能

* **高性能实时渲染管线** - 基于 Bevy 引擎，CPU/GPU 渲染支持，保证高帧率与时间一致性
* **多视角观测系统** - 自由视角、第一人称、第三人称视角切换（F3键）

---

### 🔄 近期计划

* **ROS2 自定义相机外参支持**

---

### 🚀 规划中功能

* **多机器人协同仿真**（步兵 / 英雄 / 哨兵）
* **弹道模拟与落点校准验证**
* **相机成像参数模拟**（曝光、白平衡、畸变）
* **多光照条件与环境变化模拟**

---

## 💡 使用说明

### ROS2 接口

**发布话题**

* `/camera_info`
* `/image_raw` / `image_compressed`
* `/tf`
* `/gimbal_pose`
* `/odom_pose`
* `/camera_pose`

**订阅话题**

* `/armor_solver/cmd_gimbal`

### Talos 共享内存接口

**发布姿势**（零拷贝共享内存）

* `odom` - 底盘里程计姿势
* `gimbal` - 云台旋转姿势
* `muzzle` - 枪口偏移姿势
* `camera` - 相机外参姿势

**订阅命令**

* `gimbal_cmd` - 云台控制命令（含开火建议）


### 控制方式

#### 己方 Infantry

| 功能   | 按键              |
|------|-----------------|
| 移动   | `W` `A` `S` `D` |
| 底盘旋转 | `Q` `E`         |
| 发射弹丸 | `Space`         |
| 云台旋转 | `↑` `↓` `←` `→` |

#### 假人 Infantry

| 功能   | 按键              |
|------|-----------------|
| 移动   | `I` `J` `K` `L` |
| 底盘旋转 | `U` `O`         |
| 云台旋转 | `F` `V` `C` `B` |

#### 假人切换

* **Tab**：切换活动假人控制权（在多个假人之间循环切换）

#### 自由视角

| 功能   | 操作                        |
|------|---------------------------|
| 移动   | `W` `A` `S` `D` + `N` `J` |
| 视角旋转 | 鼠标拖动                      |

---

### 视角切换

* **F3**：切换视角模式

    * 自由视角：全局观察，适合算法调试
    * 第一人称：操作手视角
    * 第三人称：机器人行为分析

---

### 实用功能

* **F2**：截图
* **F4**：调试信息开关
* **F5**：自瞄订阅开关

---

## 📝 项目信息

* **作者**：Blackjack200
* **团队**：Actor&Thinker 战队
* **技术栈**：Rust · Bevy · ROS2(r2r) · Talos IPC
* **交流方式**：GitHub Issues / Pull Requests
* **开源协议**：AGPL v3

---

## 🌄 演示

<div align="center">
    <img src="demo.png" width="75%">
</div>

---

## 📜 开源协议说明

本项目采用 **AGPL v3** 协议。

我们选择开放仿真基础设施，是因为 RoboMaster 视觉算法的发展依赖于**可复现的实验环境**。
通过开放核心能力，希望为社区提供一个可靠的起点，让更多战队能够在此基础上进行验证、扩展与创新。

* **作者**：Z1396
### 【跨机器局域网部署】仿真跑 Windows 笔记本、视觉跑 Linux NUC

> 适用场景：NUC（或小电脑）跑不动仿真，于是把仿真搬到笔记本上跑，
> 通过网络把**图像 + 位姿**喂给 NUC 上的视觉程序，NUC 再把**云台指令**发回来。
> 两台机器在同一局域网即可，不需要共享内存。

#### 一、链路与端口（**方向千万别搞反**）

| 方向        | 协议   | 端口            | 承载内容                                          |
| --------- | ---- | ------------- | --------------------------------------------- |
| 仿真 → NUC  | UDP  | **9571**      | 位姿 / 底盘观测 / 真值 / 相机参数 / 运行状态 / 心跳 / 图像同步包    |
| 仿真 → NUC  | TCP  | **9572**      | JPEG 图像流（1440×1080，质量 80，约 61 KB/帧）           |
| NUC → 仿真  | UDP  | **随机高位端口** ⚠ | 云台指令（含开火建议）                                   |

⚠ **最容易踩的坑（没有之一）**：仿真端收云台指令的 socket 绑的是**系统随机分配的端口**
（`UdpSocket::bind(("0.0.0.0", 0))`），**不是 9571**。
所以 NUC 端的桥**绝不能**写死"发往 `仿真机IP:9571`"，
必须先用 `recvfrom()` 拿到仿真发包时的**源地址**，再往那个地址回包。

> 这个坑的表现特别有迷惑性：**图像和位姿一切正常，但云台永远不动**——
> 因为仿真其实在监听另一个端口，你的指令全打到了没人听的 9571 上。

#### 二、启动顺序

1. **先启动 NUC 端的 `talos_ipc_bridge`**（要先监听 TCP 9572 与 UDP 9571）。
2. **再启动 Windows 上的仿真。**

顺序反过来最终也能连上（仿真会每 150 ms 自动重连一次），
但先起桥能立刻连上，也避免开局几秒的位姿被丢在没人监听的端口上。

#### 三、环境变量

| 变量                  | 取值             | 默认              | 说明                                                    |
| ------------------- | -------------- | --------------- | ----------------------------------------------------- |
| `TALOS_IPC`         | `net` / `shm`  | **`net`**       | 通道选择。`net` = 网络转发（可跨机），`shm` = memmap 共享内存（仅同机 Linux） |
| `TALOS_IPC_REMOTE`  | IP 地址          | `192.168.2.200` | **必须改成你 NUC 的真实 IP**，否则连不上                            |
| `TALOS_NET_PERF`    | `1`            | 未设置（关闭）        | 设为 `1` 时每帧打印 `[image_perf]` 各段耗时，用于调延迟                |

> `net` 是默认值，**不需要**显式设置；`talos` 也是默认编译 feature，
> 所以直接 `cargo run --release` 就是跨机网络模式。

#### 四、逐步执行

**第 1 步 · 确认两边 IP 互通**

```bash
# NUC 上查自己的 IP
ip a | grep inet
```

```powershell
# Windows 上查自己的 IP，并测试能否到达 NUC
ipconfig
ping 192.168.1.100          # 换成你的 NUC IP
```

**第 2 步 · NUC 端启动桥（监听 9571 / 9572）**

确认它真的在监听（这一步能挡掉一半的"跑不起来"）：

```bash
sudo ss -lntup | grep -E '9571|9572'
# 期望看到 udp 9571 与 tcp 9572 两行
```

**第 3 步 · Windows 防火墙放行**

TCP 9572 是仿真主动外连，一般不用管；但 **NUC 回包是入站 UDP，打到随机端口**，
很可能被 Windows 防火墙拦掉 —— 这正是"图像正常但云台不动"的另一个常见原因。

```powershell
# 以管理员身份运行，把路径换成你的 daedalus.exe
New-NetFirewallRule -DisplayName "Daedalus Talos UDP In" `
  -Direction Inbound -Protocol UDP -Action Allow `
  -Program "C:\path\to\target\release\daedalus.exe"
```

**第 4 步 · 启动仿真**

```powershell
$env:TALOS_IPC_REMOTE = "192.168.1.100"   # ← 换成你的 NUC IP
cargo run --release
```

Linux 同机调试想退回共享内存时：

```bash
export TALOS_IPC=shm
cargo run --release
```

#### 五、怎么确认它真的通了

启动后看控制台这几条日志：

| 日志                                                     | 含义                                   |
| ------------------------------------------------------ | ------------------------------------ |
| `talos ipc: net mode -> 192.168.1.100 (udp 9571, tcp 9572)` | ✅ 已切到网络模式，且**远端 IP 是你填的那个**——先核对这行 |
| `talos-net: image stream connected to 192.168.1.100:9572`   | ✅ TCP 图像流已连上                         |
| `talos-net: image connect failed: ..., retrying`            | ❌ 连不上（每 2 秒一条）→ 查 IP、桥是否在听 9572      |
| `talos-net: image stream error: ..., reconnecting`          | ⚠ 发着发着断了 → 查 NUC 是否卡死/网线             |

想要逐帧耗时数据（判断是否掉帧、编码是否变慢）：

```powershell
$env:TALOS_NET_PERF = "1"
$env:TALOS_IPC_REMOTE = "192.168.1.100"
cargo run --release
# 每帧输出：[image_perf] capture=..ms, jpeg_encode=..ms, tcp_send=..ms, total_pipeline=..ms
```

#### 六、排错表

| 现象                                       | 最可能的原因                                                    | 怎么查                                                  |
| ---------------------------------------- | --------------------------------------------------------- | ---------------------------------------------------- |
| 一直打印 `image connect failed`               | ① `TALOS_IPC_REMOTE` 填错或没填（默认 `192.168.2.200`）；② NUC 桥没启动；③ **9572 端口被别的程序占了** | 看启动日志里 `net mode ->` 后面那个 IP；NUC 上 `ss -lntup` 确认 9572 真的在 LISTEN |
| **9572 被别的程序占用**（桥死活监听不上）            | IDE / 开发工具会随机监听高位端口，正巧撞上 9572（实测某 IDE 就占过）                                        | Windows：`Get-NetTCPConnection -LocalPort 9572 -State Listen`；Linux：`ss -lntup \| grep 9572`。占用就换端口或关掉那个程序 |
| 图像通了，但**云台不动**                           | 桥把指令写死发到了 `仿真机IP:9571`，而仿真监听的是**随机端口**                   | 桥必须用 `recvfrom()` 的源地址回包                             |
| 图像通了、指令也发了，仿真还是不动                        | Windows 防火墙拦了入站 UDP 回包                                    | 临时 `Set-NetFirewallProfile -DisabledInterfaceAliases` 试，或加放行规则 |
| 一开始有图，几秒后卡住不动                            | 桥（NUC 侧）停止读取 TCP，发送缓冲憋满                                   | 看有没有 `image stream error`；查 NUC 进程是否还活着               |
| 画面颜色红蓝反了                                 | Talos `IpcInput` 里还留着 `RGB2BGR`，而仿真侧 `IMAGE_ENCODE_FORMAT` 仍为 `Rgb`（两者必须配对） | 在 Talos 删掉 `cvtColor` 后，把 `net_ipc.rs` 里 `IMAGE_ENCODE_FORMAT` 改回 `Bgr` |
| Windows 上设了 `TALOS_IPC=shm` 却连不上           | shm 是 Linux memmap 实现，Windows 跨机请用 `net`                  | 不要设 `TALOS_IPC`，或明确设为 `net`                           |

#### 七、协议要点（给写桥 / 排查的人）

* 魔数 `0x54414C06`，版本 `1`，全链路**小端**，结构体直接 memcpy。
* UDP 包 = 32 字节包头 + 载荷；TCP 图像帧 = 40 字节帧头 + JPEG 字节。
* **图像与位姿必须按 `frame_seq` 配对**：图像走 TCP 会跳帧，位姿走 UDP 每帧必发，
  直接"最新位姿配最新图像"会引入最多 `跳帧数 × 帧周期` 的误差（60fps 跳 2 帧 ≈ 33 ms）。
  每帧图像完整发出后，仿真会补发一个 `PKT_TYPE_IMAGE_SYNC(9)`（载荷 = 该帧 `frame_seq` + `timestamp_ns`），
  桥应缓存最近若干帧位姿，收到 sync(seq=X) 后**只用 seq==X 的位姿**配图像 X。

**包类型取值**

| `pkt_type` | 含义                        | 通道             |
| ---------- | ------------------------- | -------------- |
| 1          | 位姿（odom/gimbal/muzzle/camera） | UDP            |
| 2          | 底盘观测                      | UDP            |
| 3          | 真值批次                      | UDP            |
| 4          | 相机参数                      | UDP（每秒重发一次）    |
| 5          | 运行状态                      | UDP            |
| 6          | 心跳                        | UDP（≥10 Hz）    |
| 7          | 云台指令                      | UDP（NUC → 仿真）  |
| 8          | 图像                        | TCP            |
| 9          | **图像同步（seq 配对用）**         | UDP            |

#### 八、没有桥也能自测：链路探测脚本

仓库附带 `tools/talos_bridge_probe.py`，它可以**冒充一个桥**——监听 9571/9572，
打印收到的每一帧图像的序号、体积、帧率，以及位姿包，并可回发一条云台指令验证回程。
在还没接真桥、或怀疑"到底谁没发数据"时，先用它定位。

```bash
# NUC 上（或任意一台机器）跑，Windows 端把 TALOS_IPC_REMOTE 指向它
python3 tools/talos_bridge_probe.py --send-gimbal-cmd
```

#### 九、不用 NUC 也能自测：本机自环

在还没接真桥、或想确认"到底是不是仿真端的问题"时，可以让**仿真连自己**：
探测脚本冒充桥，绑在本机某个网卡 IP 上，仿真把 `TALOS_IPC_REMOTE` 指向同一个 IP。
这样不需要第二台机器，就能验证仿真端的图像/位姿/同步包/回程是否都正常。

```bash
# 1) 先起探测脚本（绑到本机某张网卡的 IP，别用 127.0.0.1，见下方说明）
python tools/talos_bridge_probe.py --host 192.168.2.100 --send-gimbal-cmd --duration 30
```

```powershell
# 2) 另开一个终端，让仿真连自己
$env:TALOS_IPC_REMOTE = "192.168.2.100"
cargo run --release
```

**一个健康的结果长这样**（1440×1080 / q80，本机千兆回环实测）：

```
--- 帧 3436 帧（110.6 fps，共 208.1 MB，跳号 15，坏帧 0）---
    UDP 包：POSE=17265, CHASSIS_OBS=3453, GROUND_TRUTH=3540,
            CAMERA_INFO=22, RUNTIME_STATE=1, HEARTBEAT=5, IMAGE_SYNC=3436
    仿真 publisher 源地址：192.168.2.100:53409  ← 云台指令必须回这里
    仿真 sync 源地址：192.168.2.100:53410
```

怎么读这几行：
* **坏帧 0** —— 每帧 JPEG 都以 `FF D8` 开头且长度与帧头声明一致，说明 TCP 字节流没被写坏；
* **跳号 15 / 3436（约 0.4%）** —— 编码跟不上时只会丢极少数帧，属于正常；
* **`IMAGE_SYNC` 数量应当等于图像帧数**（上面都是 3436）—— 它是"图像-位姿配对"的信号，对不上说明配对会错位；
* **`POSE` ≈ 图像帧数 × 5**（odom / gimbal / muzzle / camera / 底盘观测）；
* **`CAMERA_INFO` 每秒重发一次**，所以长时间采样下它远小于帧数是正常的；
* **`publisher` 源端口是随机的**（示例里 53409，**不是 9571**）—— 这正是第一节强调的那个坑，桥必须回这个端口。

自环时看到 `image stream error: ... (os error 10053), reconnecting` 是**正常的**：
那是探测脚本 `--duration` 到期主动断开，仿真随即重连，不是故障。

#### 十、自环时的三个实操坑

| 坑 | 现象 | 解决 |
| --- | --- | --- |
| **不能用 `cargo build` 后直接双击/执行 exe** | `error while loading shared libraries: ... api-ms-win-crt...dll`，或 `bevy_dylib-*.dll => not found` | 项目开了 bevy 的 `dynamic_linking`，`bevy_dylib` 与 `std` 都是 DLL，**只有 `cargo run` 会把它们的搜索路径配好**。一律用 `cargo run --release` |
| **多网卡要用 `--host` 指定** | 探测脚本显示"还没收到" | 机器上同时有以太网 / WiFi / VirtualBox 网卡时，别的程序可能占着 `127.0.0.1:9572`（IDE 常干这事）。用 `ipconfig` 挑一个真实网卡 IP，探测脚本用 `--host` 绑它，仿真也连它 |
| **回程要开自瞄才看得出效果** | 日志一直打印 `本窗口自瞄未开启（process_subscription 0 帧被调度）` | 云台指令回程默认不参与调度。按 **F5** 打开自瞄订阅开关，再看 `auto-aim cmd rate` 是否变成非 0 |

---
