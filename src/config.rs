//! 配置：把 `config.toml` 里的参数解析成一组类型安全的结构体，并支持**热重载**。
//! 三层结构：
//! 1. `SimulationConfig` 是根结构（同时是 Bevy 资源），其字段各是一"块"子配置；
//! 2. 每个子配置结构体都带默认值（手写 `impl Default`），TOML 里没写的字段自动取默认；
//! 3. `ConfigPlugin` 在启动时加载配置、启动文件监听；之后每次 `config.toml` 被保存，
//!    `config_hot_reload` 系统都会重新加载并就地更新资源（部分字段还会同步到物理资源）。
//! 热重载数据流：`notify`（后台线程）侦测文件改动 → 经 crossbeam channel 发送事件 →
//! 主线程系统 `config_hot_reload` 用 `try_recv` 非阻塞取事件 → 重新解析 TOML → 覆盖资源。
//! 单位约定（各字段注释已标注）：角度类配置多以"度(deg)"存储、使用处再 `to_radians()` 转弧度；
//! 角速度 rad/s；线速度 m/s；距离 m；频率 Hz；质量 kg。改配置时务必注意单位。

use avian3d::prelude::SubstepCount;
use bevy::prelude::*;
// crossbeam 的收发端与无界通道构造函数；用于"文件监听线程 → 主线程"的线程安全通信。
use crossbeam_channel::{Receiver, Sender, unbounded};
// notify 库：跨平台文件系统监听（Event=事件，RecommendedWatcher=平台推荐监听器，Watcher=trait）。
use notify::{Event, RecommendedWatcher, RecursiveMode, Watcher};
// serde 的反序列化派生：从 TOML 文本构造结构体。
use serde::Deserialize;
use std::path::Path;

// `#[derive(Resource)]` 使其成为全局唯一资源；`Deserialize` 从 TOML 解析；
// `Reflect` 生成运行时类型信息（egui 检视器/调试用）；`Clone` 便于整份替换（热重载时）。
#[derive(Resource, Deserialize, Reflect, Clone)]
#[reflect(Resource)]
pub struct SimulationConfig {
    // `#[serde(default)]`：TOML 里缺这个字段就用该类型的 `Default::default()` 补上。
    #[serde(default)]
    pub window: WindowConfig, // 窗口配置
    #[serde(default)]
    pub debug: DebugConfig, // 调试配置
    #[serde(default)]
    pub preview: PreviewConfig, // 预览配置
    #[serde(default)]
    pub render: RenderConfig, // 渲染配置
    #[serde(default)]
    pub capture: CapturePipelineConfig, // 采集管道配置
    // 以下四项没有 `#[serde(default)]`：config.toml 必须提供对应小节，否则整体解析失败
    //（失败时 Default::default() 会回退到全默认值，见文件末尾）。
    pub physics: PhysicsConfig, // 物理配置
    pub vehicle: VehicleConfig, // 车辆配置
    #[serde(default)]
    pub mecanum: MecanumConfig, // 麦克纳姆轮配置
    pub projectile: ProjectileConfig, // 投射体配置
    pub camera: CameraConfig, // 相机配置
}

// 窗口子配置。`Deserialize` 从 TOML 读；`Reflect`+`Clone` 便于反射/复制。
#[derive(Deserialize, Reflect, Clone)]
pub struct WindowConfig {
    // 垂直同步/呈现模式的字符串（由 main.rs 的 present_mode_from_config 解析成枚举）。
    pub present_mode: String,
}

impl Default for WindowConfig {
    fn default() -> Self {
        Self {
            // 默认不锁帧：让离屏采集（Talos/ROS2）能超过 60Hz 运行。
            present_mode: "auto_no_vsync".to_string(),
        }
    }
}
    
#[derive(Deserialize, Reflect, Clone)]
// 结构体级 `#[serde(default)]`：小节内缺失的字段用本结构体 `Default` 实现里的值补齐。
#[serde(default)]
pub struct DebugConfig {
    // 是否打印 FPS/帧时间诊断日志。
    pub diagnostics: bool,
}

impl Default for DebugConfig {
    fn default() -> Self {
        Self {
            diagnostics: false,
        }
    }
}

#[derive(Deserialize, Reflect, Clone)]
pub struct PreviewConfig {
    // 是否启用预览（离屏渲染预览通道）。
    pub enabled: bool,
}

impl Default for PreviewConfig {
    fn default() -> Self {
        Self { enabled: true }
    }
}

#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct RenderConfig {
    // 主平行光的照度，单位：勒克斯（lux）。
    pub illuminance: f32,
    // 是否开启阴影（阴影贴图开销大）。
    pub shadows: bool,
    // 主相机是否开启 FXAA 抗锯齿。
    pub main_camera_fxaa: bool,
}

impl Default for RenderConfig {
    fn default() -> Self {
        Self {
            illuminance: 50.0, // 主平行光的照度，单位：勒克斯（lux）
            shadows: false,   // 阴影渲染开关，阴影显存开销巨大，战车场景容易爆显存，这里关闭
            main_camera_fxaa: false,  // 主预览相机FXAA快速抗锯齿，画面边缘减少锯齿，开销低
        }
    }
}

#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct PhysicsConfig {
    // 每个物理步内部细分的子步数：越大越稳定、越费 CPU。
    pub substep_count: u32,
    // 固定物理频率，单位：Hz（与渲染帧率解耦，决定 FixedUpdate 节拍）。
    pub fixed_hz: f64,
}

impl Default for PhysicsConfig {
    fn default() -> Self {
        Self {
            substep_count: 8,
            fixed_hz: 120.0,
        }
    }
}

#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct VehicleConfig {
    // 底盘偏航(yaw)角速度，单位：rad/s。
    pub rotation_speed: f32,
    // 偏航角加速度上限，单位：rad/s²（限制角速度变化率，带来"加速感"）。
    pub yaw_acceleration: f32,
    // 底盘俯仰/侧倾角速度，单位：rad/s。
    pub tilt_rotation_speed: f32,
    // 云台旋转角速度，单位：rad/s。仅作用于**手动/遥控**云台；自瞄闭环用 gimbal_pid 的 max_rate。
    pub gimbal_rotation_speed: f32,
    // 手控云台角速度一阶平滑的时间常数，单位：秒（越大越绵、越小越跟手；0 = 关闭平滑）。
    // 键盘/方向键输入是 -1/0/1 的阶跃量，不平滑会出现"按下即满速、松手即停"的生硬感。
    pub gimbal_manual_smooth_tau: f32,
    // 云台俯仰角限位（正负对称），单位：rad（0.785 ≈ 45°）。
    pub gimbal_pitch_limit: f32,
    // 自瞄云台直控开关：
    // false = 走 PID 闭环，云台像真实电机一样平滑追踪；
    // true  = 直接把视觉端目标设成云台姿态，跳过 PID/速率限制，适合“先打准、不用仿电机”。
    pub gimbal_direct_control: bool,
    // 底盘最大线速度，单位：m/s。
    pub max_speed: f32,
    // 底盘线加速度，单位：m/s²。
    pub linear_acceleration: f32,
    // 加速曲线指数（无量纲，>1 时低速更灵敏/高速更"绵"）。
    pub acceleration_exponent: f32,
    // 嵌套的云台 PID 配置；`#[serde(default)]` 允许 TOML 省略该小节。
    #[serde(default)]
    pub gimbal_pid: GimbalPidConfig,
    // 嵌套的云台**电机动力学**配置（GM6020/DM4310 真实参数），省略则取默认真机值。
    #[serde(default)]
    pub gimbal_dynamics: GimbalDynamicsConfig,
}

impl Default for VehicleConfig {
    fn default() -> Self {
        Self {
            rotation_speed: 3.0,
            yaw_acceleration: 24.0,
            tilt_rotation_speed: 3.0,
            gimbal_rotation_speed: 3.0,
            gimbal_manual_smooth_tau: 0.10,
            gimbal_pitch_limit: 0.785,
            gimbal_direct_control: false,
            max_speed: 4.0,
            linear_acceleration: 8.0,
            acceleration_exponent: 10.0,
            gimbal_pid: GimbalPidConfig::default(),
            gimbal_dynamics: GimbalDynamicsConfig::default(),
        }
    }
}

/// 云台闭环追踪的增益参数——所有远程/自瞄指令都走这套 PID。
/// 偏航与俯仰两轴的惯量、行程不同，因此分别整定（两条独立参数）。
#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct GimbalPidConfig {
    // 偏航轴 PID。
    pub yaw: GimbalAxisPidConfig,
    // 俯仰轴 PID。
    pub pitch: GimbalAxisPidConfig,
}

impl Default for GimbalPidConfig {
    fn default() -> Self {
        Self {
            yaw: GimbalAxisPidConfig {
                kp: 12.0,
                ki: 0.5,
                kd: 0.35,
                integral_limit: 0.5,
                max_rate: 20.0,
                accel_lead_s: 0.0,
                setpoint_lead_gain: 1.0,
            },
            pitch: GimbalAxisPidConfig {
                kp: 10.0,
                ki: 0.5,
                kd: 0.3,
                integral_limit: 0.5,
                max_rate: 12.0,
                accel_lead_s: 0.0,
                setpoint_lead_gain: 1.0,
            },
        }
    }
}

#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct GimbalAxisPidConfig {
    // 比例增益（无量纲）。
    pub kp: f32,
    // 积分增益（无量纲）。
    pub ki: f32,
    // 微分增益（无量纲）。
    pub kd: f32,
    /// 积分项累积误差的限幅，单位：rad·s（防止积分饱和 windup）。
    pub integral_limit: f32,
    /// 该轴指令角速度的饱和上限，单位：rad/s。
    pub max_rate: f32,
    /// 把**视觉端下发的**角加速度折算成速度前馈的时间常数，单位：秒。
    /// 这是与真机电控同构的做法：电控收到的就是 (角度, 角速度, 角加速度) 三件套，
    /// 其中加速度项按"速度环等效滞后时间"折算成额外的角速度。
    /// 注意与已删除的 `accel_ff_gain` 的区别：那个乘的是**仿真端差分估计**的 α
    /// （噪声放大 1/dt²，实测不可用，已彻底移除）；这里乘的是视觉直接下发的解析值，
    /// 无差分噪声。0 = 不启用（默认，行为与之前完全一致）。
    /// 建议从 0.02 起试；纯运动学模型（dynamics.enabled=false）下它等价于提前量，
    /// 过大会超前过冲。
    pub accel_lead_s: f32,
    /// Fraction of the setpoint low-pass lag to cancel (dimensionless, 0.0~1.0).
    /// 设定值滞后补偿的**比例**（无量纲，0.0~1.0）。补偿量为 `(参考值 − 低通值) × 该值`。
    ///
    /// 0.0 = 不补偿（`set` 就是纯低通值，抗噪最好、滞后最大）；
    /// 1.0 = 完全补偿（`set` 恰等于参考值，零滞后、零平滑）。
    /// 中段匀速时 `(参考值 − 低通值)` 精确等于解析滞后 `τ×ω`，所以 1.0 就是"把低通完全抵消"。
    ///
    /// 【为什么不是 `ω×τ` 的倍率】旧实现乘的是视觉下发的角速度，那个值在拐点晚约 250ms，
    /// 会把 `set` 继续推向旧方向（实测拐点 `err_lpf` 0.49°），而中段又偏小（欠 0.46°）。
    /// 改用 `(参考值 − 低通值)` 后不依赖任何外部 rate，两头同时修好。
    /// 建议 0.7~0.9；被钳在 1.0 以内（超过就是给 `set` 加恒定超前偏置，必然过冲）。
    pub setpoint_lead_gain: f32,
}

impl Default for GimbalAxisPidConfig {
    fn default() -> Self {
        Self {
            kp: 12.0,
            ki: 0.5,
            kd: 0.35,
            integral_limit: 0.5,
            max_rate: 20.0,
            accel_lead_s: 0.0,
            setpoint_lead_gain: 1.0,
        }
    }
}

/// 单轴**真实电机**的动力学参数——用于缩小 sim-to-real 差距。
/// 背景：原来云台是"运动学限幅"模型（PID 输出角速度后直接积分），等价于假设电机
/// 有无穷大的扭矩、能瞬间达到任意角速度。真机做不到：GM6020 / DM4310 的扭矩有上限、
/// 转速随扭矩线性下降、负载惯量决定角加速度。仿真里"丝滑"而真机"跟不上"，差的就是这一层。
/// 模型：角速度指令 → 速度环扭矩 → 转速-转矩包络饱和 → 电流环一阶滞后 →
/// 减去摩擦与重力 → α = (T_motor − T_load) / J → 积分成角速度 → 积分成角度。
/// 默认值取自官方手册：yaw = DJI GM6020（直驱），pitch = 达妙 DM4310（10:1 减速 + MIT 模式）。
/// 标注【待实测】的项官方不提供，当前按典型结构估算，实测后直接改数字即可。
#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct GimbalAxisDynamicsConfig {
    /// 是否启用真实电机动力学。false = 退回旧的"运动学限幅"行为（调试/对比用）。
    pub enabled: bool,
    /// 转轴总转动惯量（含减速器折算到输出轴的反射惯量），单位：kg·m²。【待实测】
    /// 减速比 N 的电机，转子惯量要乘 N² 后计入——DM4310 是 10:1，即 ×100。
    pub inertia: f32,
    /// 电机峰值扭矩，单位：N·m。与转速-转矩包络取小者生效。
    pub peak_torque: f32,
    /// 空载（零扭矩）转速，单位：rad/s。GM6020 320rpm=33.51，DM4310 200rpm=20.94。
    pub no_load_speed: f32,
    /// 转速-转矩梯度：每输出 1 N·m 扭矩所掉落的角速度，单位：(rad/s)/(N·m)。
    /// GM6020 手册 156 rpm/(N·m)；DM4310 由 (空载200 − 额定120)rpm ÷ 额定3N·m 推得。
    /// 由此得到包络 T_max(ω) = (ω_noload − |ω|) / gradient，ω=0 时即为堵转扭矩。
    pub torque_gradient: f32,
    /// 速度环比例增益，单位：N·m/(rad/s)。
    /// 取值使速度环时间常数 J/kp 明显小于机械加速时间，于是瓶颈落在扭矩饱和而非速度环。
    /// 稳定性要求 kp·dt/J < 2（dt=5ms 控制步），默认值留有约 2 倍余量。
    pub velocity_kp: f32,
    /// 电机电流/速度环的一阶滞后时间常数，单位：s（含 CAN 指令周期与 FOC 响应）。
    pub motor_lag: f32,
    /// 粘性摩擦系数（正比于角速度的那部分），单位：N·m·s/rad。【待实测】
    pub viscous_friction: f32,
    /// 库仑摩擦扭矩（与方向相反的常量部分），单位：N·m。减速轴的这一项明显大于直驱轴。【待实测】
    pub coulomb_friction: f32,
    /// 齿轮回差的全行程宽度，单位：rad（输出轴侧）。直驱轴填 0。【待实测】
    /// 10:1 行星减速箱典型 0.1°~0.5°；3.2m 处 0.3° 就是约 1.7cm 的弹着偏移。
    pub backlash: f32,
    /// 重力不平衡力矩幅值，单位：N·m。实际力矩 = 幅值 × cos(当前 pitch 角)。
    /// 水平回转轴（yaw）填 0；pitch 轴重心不在轴线上时为正值。【待实测】
    pub gravity_bias: f32,
    /// 是否把重力偏置作为**力矩前馈**下发。
    /// 对应 DM4310 MIT 模式的 t_ff 通道——实测出 gravity_bias 后直接前馈，可把 pitch 静差压到近零。
    /// false 时重力完全由闭环硬吃，会留下常驻静差（GM6020 没有开放前馈通道）。
    pub feedforward_gravity: bool,
}

impl Default for GimbalAxisDynamicsConfig {
    /// 默认为 **GM6020（yaw 轴）** 的官方手册值，便于只配置 pitch 时 yaw 自动取真机参数。
    fn default() -> Self {
        Self {
            enabled: true,
            // 【待实测】云台 yaw 需带动整个 pitch 组件+相机+枪管（约 2~3kg，回转半径 ~0.1m）。
            inertia: 0.025,
            // 【待实测】手册未给峰值，按 CAN 电流上限约 3A × 741 mN·m/A ≈ 2.2 N·m 推算。
            peak_torque: 2.2,
            no_load_speed: 33.51,  // 手册：320 rpm
            torque_gradient: 16.34, // 手册：156 rpm/(N·m)
            velocity_kp: 4.0,
            motor_lag: 0.015,
            viscous_friction: 0.02,
            coulomb_friction: 0.05,
            backlash: 0.0, // 直驱，无齿轮回差
            gravity_bias: 0.0, // 水平轴，无重力偏置
            feedforward_gravity: false,
        }
    }
}

/// 双轴电机动力学配置：yaw 与 pitch 用不同型号电机，必须分别填。
#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct GimbalDynamicsConfig {
    /// 偏航轴电机动力学（默认 GM6020 直驱）。
    pub yaw: GimbalAxisDynamicsConfig,
    /// 俯仰轴电机动力学（默认 DM4310，10:1 减速 + MIT 模式）。
    pub pitch: GimbalAxisDynamicsConfig,
}

impl Default for GimbalDynamicsConfig {
    fn default() -> Self {
        Self {
            yaw: GimbalAxisDynamicsConfig::default(),
            pitch: GimbalAxisDynamicsConfig {
                enabled: true,
                // 【待实测】pitch 组件约 1.5kg / 回转半径 ~0.06m → 约 0.0054，
                // 再加 DM4310 转子惯量经 10:1 减速反射（×100）约 0.002。
                inertia: 0.006,
                peak_torque: 7.0,   // 手册：峰值 7 N·m（额定连续 3 N·m）
                no_load_speed: 20.94, // 手册：200 rpm
                // (200−120) rpm ÷ 3 N·m = 26.67 rpm/(N·m)；校验：3 N·m 时剩 120 rpm，与手册吻合。
                torque_gradient: 2.79,
                velocity_kp: 1.2,
                motor_lag: 0.010,
                viscous_friction: 0.05,
                coulomb_friction: 0.15, // 行星减速箱的摩擦明显大于直驱
                backlash: 0.005,        // 【待实测】约 0.29°，行星减速箱典型 0.1°~0.5°
                // 【待实测】约 1.5kg × 9.8 × 0.03m 偏心 ≈ 0.44 N·m，占额定扭矩 15%，不补偿就是常驻静差。
                gravity_bias: 0.44,
                feedforward_gravity: true, // DM4310 MIT 有 t_ff 通道，直接前馈掉
            },
        }
    }
}

#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct MecanumConfig {
    // 麦克纳姆轮半径，单位：m。
    pub wheel_radius_m: f32,
    // 半轴距（前后轮中心距的一半），单位：m。
    pub half_wheelbase_m: f32,
    // 半轮距（左右轮中心距的一半），单位：m。
    pub half_trackwidth_m: f32,
}

impl Default for MecanumConfig {
    fn default() -> Self {
        Self {
            wheel_radius_m: 0.076,
            half_wheelbase_m: 0.18,
            half_trackwidth_m: 0.15,
        }
    }
}

#[derive(Deserialize, Reflect, Clone)]
pub struct ProjectileConfig {
    // 子弹存活时长，单位：s（超时销毁）。
    pub lifetime: f32,
    // 子弹初速度，单位：m/s。
    pub speed: f32,
    // 射击冷却时间，单位：s。
    pub cooldown: f32,
    // 发射延迟：开火触发到真正出膛的时间，单位：s。
    // 出膛时会重新读取当前枪口位姿，模拟“命令到出弹”的物理延迟。
    pub launch_delay: f32,
    // 子弹直径，单位：m（17mm = 0.017）。
    pub diameter: f32,
    // 子弹质量，单位：kg。
    pub mass: f32,
    // 碰撞摩擦系数（无量纲）。
    pub friction: f32,
    // 线性阻尼，单位：1/s（越大越快减速）。
    pub linear_damping: f32,
    // 嵌套的空气阻力配置；`#[serde(default)]` 允许省略。
    #[serde(default)]
    pub aerodynamics: ProjectileAerodynamicsConfig,
}

#[derive(Deserialize, Reflect, Clone)]
pub struct ProjectileAerodynamicsConfig {
    // 是否启用空气阻力计算。
    pub enabled: bool,
    // 空气密度，单位：kg/m³。
    pub air_density: f32,
    // 阻力系数（无量纲）。
    pub drag_coefficient: f32,
    // 风速矢量，单位：m/s（世界坐标系 [x, y, z]）。
    pub wind: [f32; 3],
}

impl Default for ProjectileAerodynamicsConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            // 单位 kg/m³ —— 海平面（15°C）空气密度。
            air_density: 1.225,
            // Drag coefficient for a smooth sphere, typical Re for 17mm @ ~25m/s.
            // 光滑球体的阻力系数（17mm 弹丸在约 25m/s 时的典型雷诺数下取值）。
            drag_coefficient: 0.47,
            // 单位 m/s —— 世界坐标系下的风速。
            wind: [0.0, 0.0, 0.0],
        }
    }
}

#[derive(Deserialize, Reflect, Clone)]
pub struct CameraConfig {
    // 相机垂直视场角，单位：度(deg)（使用处会 to_radians() 转弧度）。
    pub fov: f32,
    // 自由相机移动速度，单位：m/s。
    pub free_move_speed: f32,
    // 跟随相机相对目标的偏移，单位：m（[x, y, z]）。
    pub follow_offset: [f32; 3],
    // 鼠标灵敏度（像素位移 → 角度的比例系数）。
    pub mouse_sensitivity: f32,
}

#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct CapturePipelineConfig {
    // 彩色采集通道配置。
    pub color: CaptureStreamConfig,
}

impl Default for CapturePipelineConfig {
    fn default() -> Self {
        Self {
            color: CaptureStreamConfig::default(),
        }
    }
}

#[derive(Deserialize, Reflect, Clone)]
#[serde(default)]
pub struct CaptureStreamConfig {
    // 采集图像宽度，单位：像素。
    pub width: u32,
    // 采集图像高度，单位：像素。
    pub height: u32,
}

impl Default for CaptureStreamConfig {
    fn default() -> Self {
        Self {
            width: 1440,
            height: 1080,
        }
    }
}

impl SimulationConfig {
    /// 从当前工作目录的 `config.toml` 读取并解析配置。
    /// 返回 `Result`：文件缺失或 TOML 语法错误都以 `Err` 上报（错误被装箱成 trait 对象以便统一返回）。
    pub fn load() -> Result<Self, Box<dyn std::error::Error + Send + Sync>> {
        // `read_to_string` 失败（文件不存在等）会经 `?` 直接返回 Err。
        let content = std::fs::read_to_string("config.toml")?;
        // `toml::from_str` 按各结构体的 `#[derive(Deserialize)]` 把文本解析成 `SimulationConfig`。
        Ok(toml::from_str(&content)?)
    }
}

impl Default for SimulationConfig {
    fn default() -> Self {
        // `unwrap_or_else`：加载成功就用它；失败则打一条警告并回退到下面的全默认值。
        Self::load().unwrap_or_else(|e| {
            warn!("Failed to load config.toml: {}, using defaults", e);
            Self {
                window: WindowConfig::default(),
                debug: DebugConfig::default(),
                preview: PreviewConfig::default(),
                render: RenderConfig::default(),
                capture: CapturePipelineConfig::default(),
                physics: PhysicsConfig::default(),
                vehicle: VehicleConfig::default(),
                mecanum: MecanumConfig::default(),
                projectile: ProjectileConfig {
                    lifetime: 5.0,
                    speed: 25.0,
                    cooldown: 0.1,
                    launch_delay: 0.01,
                    diameter: 0.017,
                    mass: 0.017,
                    friction: 1.1,
                    linear_damping: 0.0,
                    aerodynamics: ProjectileAerodynamicsConfig::default(),
                },
                camera: CameraConfig {
                    fov: 45.0,
                    free_move_speed: 8.0,
                    follow_offset: [0.0, 3.0, 2.0],
                    mouse_sensitivity: 0.003,
                },
            }
        })
    }
}

// 保存文件监听器与事件接收端。作为资源常驻，其存在本身就维持着监听线程存活
//（`_watcher` 若被丢弃，文件监听会随之停止——下划线前缀表示"仅作持有，不直接读"）。
#[derive(Resource)]
pub struct ConfigWatcher {
    _watcher: RecommendedWatcher,
    receiver: Receiver<Result<Event, notify::Error>>,
}

pub struct ConfigPlugin;

impl Plugin for ConfigPlugin {
    fn build(&self, app: &mut App) {
        // 先加载一份配置（失败会回退默认），随后插入为资源。
        let config = SimulationConfig::default();

        // 用 crossbeam 通道搭建文件监听器，保证跨线程安全（监听线程 send，主线程 recv）。
        let (tx, rx): (
            // `Sender` 是发送端，`Receiver` 是接收端。
            // `Result` 是为了处理可能的错误（如文件不存在）。
            Sender<Result<Event, notify::Error>>,//事件发送端
            // 监听器把事件塞进通道，主线程从通道取。
            // 监听器在后台线程执行，主线程在主线程执行。
            Receiver<Result<Event, notify::Error>>,//事件接收端
        ) = unbounded(); // 创建一个无界通道：可以无限发送事件，不会阻塞接收端。
        let watcher_result = RecommendedWatcher::new(
            // 监听回调在后台线程执行：把事件塞进通道即可，不直接碰世界数据。
            move |res| {
                let _ = tx.send(res);//
            },
            notify::Config::default(),//默认配置
        );

        // `match` 处理创建监听器的成功/失败。
        match watcher_result {
            Ok(mut watcher) => {
                // `RecursiveMode::NonRecursive`：只监听 config.toml 本身，不递归目录。
                if let Err(e) = watcher.watch(Path::new("config.toml"), RecursiveMode::NonRecursive)
                {
                    warn!("Failed to watch config.toml: {}", e);
                } else {
                    info!("Config hot-reload enabled for config.toml");
                    // 把监听器与接收端存成资源，并注册热重载系统。
                    app.insert_resource(ConfigWatcher {
                        _watcher: watcher,
                        receiver: rx,
                    });
                    app.add_systems(Update, config_hot_reload);
                }
            }
            Err(e) => {
                warn!("Failed to create config watcher: {}", e);
            }
        }

        // 插入配置资源并注册其反射类型（供检视器/序列化使用）。
        app.insert_resource(config)
            .register_type::<SimulationConfig>();
    }
}

/// 每帧检查配置文件是否被改动；有则重新加载并就地更新。
/// 参数用 `Option<Res<...>>` / `Option<ResMut<...>>`：即使这些资源不存在（如无监听器、
/// 未跑物理）系统也能安全运行——取不到就跳过相应更新。
fn config_hot_reload(
    mut config: ResMut<SimulationConfig>,
    watcher: Option<Res<ConfigWatcher>>,
    mut substeps: Option<ResMut<SubstepCount>>,
    mut fixed_time: Option<ResMut<Time<Fixed>>>,
) {
    // 没有监听器资源就直接返回（热重载未启用）。
    let Some(watcher) = watcher else {
        return;
    };

    // 非阻塞地检查文件改动：`try_recv` 取不到就报 Err，`while let Ok(Ok(...))` 循环取直到通道空。
    while let Ok(Ok(event)) = watcher.receiver.try_recv() {
        // 同时接受"修改"与"新建"事件：部分编辑器保存配置时是"删除旧文件 + 新建同名文件"，
        // 只监听 modify 会漏掉这种保存方式，导致热重载静默失效。
        if event.kind.is_modify() || event.kind.is_create() {
            match SimulationConfig::load() {
                Ok(new_config) => {
                    info!("Config reloaded successfully");
                    // 物理子步数这类"引擎持有的资源"需要单独同步（不只是覆盖配置资源）。
                    if let Some(substeps) = substeps.as_deref_mut() {
                        substeps.0 = new_config.physics.substep_count;
                    }
                    // 固定时间步也随配置更新；`.max(1.0)` 防止 0 导致异常。
                    if let Some(fixed_time) = fixed_time.as_deref_mut() {
                        *fixed_time = Time::<Fixed>::from_hz(new_config.physics.fixed_hz.max(1.0));
                    }
                    // 最后整体替换配置资源（`*config` 解引用后赋值）。
                    *config = new_config;
                }
                Err(e) => {
                    warn!("Failed to reload config: {}", e);
                }
            }
        }
    }
}
