//! 云台自瞄闭环：把外部视觉解算（Talos/ROS2）给出的世界系瞄准目标，经双轴 PID
//! 追踪成平滑的云台角速度——取代过去"一次性瞬移姿态"的做法，让云台像真实电机一样运动。
//! 数据流：外部解算 → `GimbalAimTracker`（作为组件挂在云台上，代表"自瞄当前有目标"）
//! → 本文件每帧算误差 → PID → 更新 `InfantryGimbal` 与 `Transform`。
//! 电机物理层：PID 输出的**角速度指令**并不直接积分成姿态，而是先过
//! `integrate_axis_dynamics()`（扭矩饱和 + 转速-转矩包络 + 摩擦 + 惯量 + 齿轮回差），
//! 这样仿真里的云台才和真机的 GM6020 / DM4310 一样"加不上去、跟不动"。

use bevy::prelude::*;

use crate::components::{Controlled, InfantryChassis, InfantryGimbal, InfantryLaunchOffset};
use crate::config::{GimbalAxisDynamicsConfig, GimbalAxisPidConfig, SimulationConfig};

/// 中文：外部自瞄解算给出的"炮口系绝对瞄准目标"（单位弧度）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GimbalAimTarget {
    /// 偏航角（弧度）
    pub yaw: f32,
    /// 俯仰角（弧度）
    pub pitch: f32,
}

impl GimbalAimTarget {
    /// 中文：解算方给出的角度以**度**为单位，且 pitch 是从**竖直轴**量起的——
    /// 故这里换算成弧度，并把 pitch 减 90° 转成"从水平面量起"（与 `InfantryGimbal` 一致）。
    pub fn from_solver_degrees(yaw_deg: f32, pitch_deg: f32) -> Self {
        Self {
            yaw: yaw_deg.to_radians(),
            pitch: (pitch_deg - 90.0).to_radians(),
        }
    }

    /// 把 (yaw, pitch) 合成为旋转四元数（YXZ 顺序）。
    fn rotation(self) -> Quat {
        Quat::from_euler(EulerRot::YXZ, self.yaw, self.pitch, 0.0)
    }
}

/// 中文：单轴独立 PID 环。yaw 与 pitch 各持一个，互不共享状态。
#[derive(Clone, Copy, Debug, Default)]
struct AxisPid {
    integral: f32,       // 累积误差项（带限幅，防积分饱和）
    previous_error: f32, // 上一帧误差，用于求微分
    /// 滤波后的误差变化率（rad/s），见 `DERIV_LPF_TAU`。
    deriv_lpf: f32,
}

/// 微分项的**一阶低通时间常数**（秒）。
/// D 项原来是裸差分 `(e − e_prev)/dt`，而 dt 只有 5ms —— 误差上任何一点噪声
/// 都会被放大 200 倍再乘 kd。换成传统识别后端后误差噪声变大，这一项就成了
/// "不丝滑/顿"的主要来源（闭环仿真：云台角速度二阶差分 RMS 276°/s，几乎全是 D 项）。
/// 取 20ms：正常摆动的阻尼几乎不受影响（误差 1.61°→1.58°），
/// 但抖动指标从 162 降到 52（−68%）。再大（>50ms）会把阻尼滞后得太多，反而开始超调。
const DERIV_LPF_TAU: f32 = 0.02;

impl AxisPid {
    /// 中文：输入当前角度误差，返回本轴要施加的角速度指令（弧度/秒）。
    fn step(&mut self, error: f32, config: &GimbalAxisPidConfig, dt: f32) -> f32 {
        // 积分项累加并夹在 ±integral_limit（anti-windup：防止长时间误差把积分撑爆）。
        self.integral =
            (self.integral + error * dt).clamp(-config.integral_limit, config.integral_limit);
        // 微分项 = 误差变化率，**先低通再乘 kd**（见 `DERIV_LPF_TAU`）。
        // 顺序不能反：先乘 kd 再滤波，等于把已经放大的尖峰送去滤波，饱和/截断仍会发生。
        let raw_derivative = (error - self.previous_error) / dt;
        self.previous_error = error;
        let d_alpha = (dt / (dt + DERIV_LPF_TAU)).clamp(0.0, 1.0);
        self.deriv_lpf += d_alpha * (raw_derivative - self.deriv_lpf);

        // 标准 PID：P·e + I·∫e + D·de/dt。
        let rate = error * config.kp + self.integral * config.ki + self.deriv_lpf * config.kd;
        // 输出夹在 ±max_rate（模拟电机最大角速度）。
        rate.clamp(-config.max_rate, config.max_rate)
    }
}

/// 单轴的**电机物理状态**：实际角速度、电机实际输出扭矩、齿轮间隙偏移。
/// 中文：这三项是旧"运动学限幅"模型所没有的——有了它们，云台才真正受扭矩与惯量约束。
#[derive(Clone, Copy, Debug, Default)]
struct AxisDynamicState {
    /// 输出轴实际角速度，单位：rad/s。
    rate: f32,
    /// 电机实际输出扭矩（已过电流环一阶滞后），单位：N·m。
    torque: f32,
    /// 齿轮间隙当前的咬合偏移，单位：rad，范围 ±backlash/2。直驱轴恒为 0。
    backlash_offset: f32,
}

/// 判定"转向已明确"的角速度阈值（rad/s，约 3°/s）：低于此值认为齿轮咬合侧不变，
/// 避免云台在静止抖动时反复啃间隙。
const BACKLASH_RATE_EPS: f32 = 0.05;

/// 库仑摩擦在零速附近的过渡带宽（rad/s）：|ω| 小于它时摩擦线性减小。
/// 注意 `f32::signum(0.0)` 返回的是 **+1.0** 而非 0，直接用它会让静止的云台被摩擦推着漂走。
const COULOMB_BLEND_RATE: f32 = 0.05;

// ── 目标跟踪（前馈 + 设定值）调参常量 ─────────────────────────────────────
// 这组值决定"云台跟移动目标时的滞后预算"。核心关系：对匀速目标，一阶低通会留下
// `τ × ω` 的**恒定**稳态滞后。固定 τ=0.08s、视线角速度 0.31 rad/s 时就是
// 0.025 rad ≈ 1.4°，正好把视觉侧 ±1.7° 的开火门吃穿 —— 平移靶全程打不中。
// 所以在 250Hz 密指令下把 τ 做成随速度自适应收缩。

/// 设定值低通的时间常数**上限**（秒）：目标静止/慢速时用它抑制视觉测量噪声。
const TARGET_LPF_TAU_SLOW: f32 = 0.08;
/// 设定值低通的时间常数**下限**（秒）：快速目标时不再更小，保留最低限度的噪声抑制。
const TARGET_LPF_TAU_MIN: f32 = 0.006;
/// τ 随目标角速度收缩的增益：`τ = SLOW / (1 + GAIN × |ω|)`。
/// **本次唯一开启的改动（8.0）**：0.31 rad/s 时 τ 从 0.08s 压到 ≈0.023s，
/// 一阶低通对斜坡的稳态滞后由 `0.08×0.31 = 0.0248 rad (1.42°)` 降到
/// 为什么单独开它安全：只改"设定值跟随快慢"，不改 PID 增益、不改控制频率、
/// 不加积分，闭环稳定性不受影响；静止/慢速时 τ 仍回到 0.08，测量噪声照旧被抑制。
/// （上一轮翻车是因为同时改了前馈 EMA、ki、控制频率，无法归因。）
const TARGET_LPF_RATE_GAIN: f32 = 8.0;
/// 目标角速度的物理包络（rad/s）：近距离横移的合理上限，超出视为噪声/异常值。
const MAX_TARGET_RATE: f32 = 2.5;
/// 差分估速路径的死区（rad/s）：静态目标的测量噪声换算成角速度约 0.2~0.6 rad/s。
const RATE_DEADBAND_DIFF: f32 = 0.08;
/// 视觉直给前馈的死区（rad/s）：直给值噪声小，死区可以更窄。
const RATE_DEADBAND_FF: f32 = 0.02;

/// 实测参考角速度的低通时间常数（秒），只用于给前馈做仲裁，不参与控制。
const OBS_RATE_LPF_TAU: f32 = 0.015;

/// 前馈允许超过实测速度的倍数。1.0 = 严格不超过；留一点余量是因为实测是
/// 「过去一个步长的平均」，在加速段天然偏小，卡太死会让起步变钝。
const FF_OBS_CAP_RATIO: f32 = 1.2;

/// 用实测参考角速度给前馈上闸：方向相反则清零，同向则限幅。
///
/// 抽成自由函数是为了让 yaw / pitch 走**完全相同**的判据——两轴分别手写一遍
/// 是上一次"两个判据不一致"事故的同类风险。
fn gate_by_observed(ff: f32, observed: f32) -> f32 {
    if ff * observed < 0.0 {
        0.0
    } else {
        let limit = observed.abs() * FF_OBS_CAP_RATIO;
        ff.clamp(-limit, limit)
    }
}

/// 外部前馈的一阶低通时间常数（秒）。
/// 【为什么必须滤】2026-11-19 实测：目标几乎静止（`target_yaw` 只在 0.01~0.06 之间），
/// 参考角却以约 2Hz、±0.028 rad（±1.6°）抖动 —— 这是探测器/PnP 噪声。
/// 视觉给的 `dyaw/dt` 是这条**带噪曲线**的导数，于是噪声被放大成 ±0.35 rad/s：
///     v_noise ≈ A × 2πf = 0.028 × 2π × 2 ≈ 0.35 rad/s   （实测 ff 正是 -0.35）
/// 照单全收的后果不是“抖”，而是 PID 必须反向抵消它：稳态误差 = ff/kp = 0.35/25
/// = **0.014 rad ≈ 0.8°**，刚好吃掉 ±0.02 rad 开火门的大半预算（实测 err_pid 恒为 +0.015）。
/// 【为什么一阶低通够用】它对**直流量无稳态损失**（增益恒为 1）：
/// 真实匀速目标的角速度会原样通过，只有 2Hz 这类高频噪声被压到
const FF_LPF_TAU_SLOW: f32 = 0.20;
/// 大幅摆动时的前馈低通下限（秒）。
/// 【为什么必须自适应】0.20s 是按"静止靶抗噪声"定的。但目标真的快速来回摆时
/// （实测 ±20°、约 0.5 rad/s），0.2s 的滞后会让前馈在**拐点后仍按老方向推进**
/// 0.2s，于是云台冲过头：
///     过冲 = τ × ω = 0.20 × 0.5 = 0.10 rad ≈ 5.7°  ← 与实测拐点过冲 4~5° 吻合
/// 【2026-11-20 改回 0.06】原来是 0.012，但配合 `alpha = dt/τ` 会出事：
/// 20Hz 指令下 `alpha = 0.05/0.034 = 1.47` 被 clamp 到 1.0 → **前馈直采视觉 rate**，
/// 一点平滑都没有。视觉换传统识别后端后 rate 噪声更大，直采的表现就是"不丝滑/顿"。
/// 【2026-11-20 二次调整 0.06 → 0.02】实测三种靶（平移/旋转/旋转平移）后发现：
/// 旋转靶的参考角是 **20Hz 阶梯**，云台永远落后一个台阶（约 4°）。台阶高度说明瓶颈
/// 不在增益而在"目标跳了、速度指令还要 τ 秒才跟上"。0.02s 在 20Hz 下 alpha=0.71，
/// 仍有平滑（不是直采），但滞后从 60ms 减到 20ms。
/// 【三靶实测对比】0.02 让旋转靶从 4~5° 降到 1~5°，但平移靶从 3~4° 恶化到 5~6°
///（图上青色出现细密台阶 = 前馈把噪声吃进来了：平移靶角速度变化平缓，信号不高于噪声）。
/// 折中取 0.04：旋转仍比 0.06 快 20ms，平移不再放大噪声。
/// 根治办法是按**角速度**而非摆动幅度自适应 τ（见 update_ff_tau 的 p2p 判据局限：
/// 平移与旋转的 p2p 都很大，区分不开），但那要改判据本身，先不动。
const FF_LPF_TAU_MIN: f32 = 0.04;
/// 时间常数随"参考角摆动幅度"收缩的增益：`τ = SLOW / (1 + GAIN × p2p)`。
/// 用**峰峰值**而不是位移，是因为摆动是周期性的、净位移恒为 0（这个坑踩过：
/// 曾用"净位移"判静止，结果每个周期都被判成静止）。峰峰值能干净区分：
///   - 静止靶的测量抖动：p2p ≈ 0.06 rad（±1.7°）→ τ ≈ 0.15s，抗噪优先；
///   - 真实大幅摆动：p2p ≈ 0.7 rad（±20°）→ τ 触到下限 0.06s，跟手优先。
///
/// 增益从 12 降到 4：配合下限 0.06，τ 的实际范围收窄到 0.06~0.19，
/// 避免"小幅摆动就直接掉到下限"（12 倍增益下 p2p=0.1 就几乎到底了）。
const FF_LPF_ENV_GAIN: f32 = 4.0;
/// 峰峰包络的**缓释**时间常数（秒）：峰值立即刷新，回落按此速率衰减。
/// 取 2s 是为了跨过摆动的一个周期（0.25Hz 时周期 4s，半周期 2s），不会在波谷误判成"没动"。
const FF_LPF_ENV_DECAY_S: f32 = 3.0;
/// 差分估速的 EMA 时间常数（秒）。
/// 曾试 0.03s（假设视觉 250Hz），但**没有先量实际 IPC 到达频率**就改了：
/// 若实际仍只有 ~14 条/秒，0.03s 等于几乎不滤波，单次差分噪声直接进前馈 → 云台抖。
/// 已回滚到 0.20s。等 `[gimbal_diag]` 里的"新指令/s"确认真实频率后再调。
const RATE_EMA_TAU: f32 = 0.20;

/// 把单轴的**角速度指令**经真实电机模型积分为**输出轴角度增量**（弧度）。
/// 链路与 `GimbalAxisDynamicsConfig` 的字段一一对应：
/// ① 速度环：扭矩指令 = velocity_kp × (期望角速度 − 实际角速度)；
/// ② 力矩前馈：DM4310 的 MIT 指令带独立前馈字段（t_ff），直接抵消重力不平衡；
/// ③ 扭矩能力：受转速-转矩包络 T_max(ω) = (ω_noload − |ω|) / gradient 与峰值扭矩双重封顶，
///    于是"转得越快、能出的扭矩越小"——这正是真机跟不上高速目标、而旧模型不会出现的现象；
/// ④ 电流环一阶滞后：CAN 周期 + FOC 响应，扭矩不会瞬间跳变；
/// ⑤ 负载力矩：粘性摩擦 + 库仑摩擦 + 重力不平衡；
/// ⑥ α = (T_motor − T_load) / J，积分成角速度，再积分成角度增量；
/// ⑦ 齿轮回差：换向瞬间电机先空转走完间隙，输出轴不动（直驱轴 backlash=0，整段跳过）。
/// `angle_for_gravity` 为当前轴角度（弧度），仅 pitch 用它算 cos(θ) 重力项；yaw 轴传 0.0 即可。
fn integrate_axis_dynamics(
    rate_cmd: f32,
    state: &mut AxisDynamicState,
    config: &GimbalAxisDynamicsConfig,
    angle_for_gravity: f32,
    dt: f32,
) -> f32 {
    // ① 速度环：把"想要多快"翻译成"要出多少扭矩"。
    let mut torque_cmd = config.velocity_kp * (rate_cmd - state.rate);

    // ② 重力前馈：DM4310 实测出重力偏置后可直接前馈，稳态误差压到近零。
    // GM6020 未开放力矩前馈通道，且它的 yaw 是水平轴（gravity_bias=0），本就没有重力项。
    let gravity_torque = config.gravity_bias * angle_for_gravity.cos();
    if config.feedforward_gravity {
        torque_cmd += gravity_torque;
    }

    // ③ 转速-转矩包络：ω 越高可用扭矩越小，到空载转速时归零。
    let envelope_limit =
        ((config.no_load_speed - state.rate.abs()) / config.torque_gradient).max(0.0);
    let torque_limit = envelope_limit.min(config.peak_torque);
    let torque_cmd = torque_cmd.clamp(-torque_limit, torque_limit);

    // ④ 电流/速度环一阶滞后（CAN 指令周期 + FOC 响应）。
    let lag_alpha = (dt / (dt + config.motor_lag)).clamp(0.0, 1.0);
    state.torque += lag_alpha * (torque_cmd - state.torque);

    // ⑤ 负载力矩：粘性摩擦 + 库仑摩擦 + 重力不平衡。
    // 重力**始终**存在于负载侧（物理事实，不会因为前馈了就消失）；
    // 前馈的作用是让电机提前多出一份等量的反向扭矩把它顶掉，二者在 α 里相消。
    // 关闭前馈时，闭环必须留出 G/velocity_kp 的角速度误差才能硬扛住重力，
    // 表现为 pitch 的常驻静差（默认参数下约 1.75°，3.2m 处约 9.8cm）——正是前馈要消灭的东西。
    let coulomb = config.coulomb_friction * (state.rate / COULOMB_BLEND_RATE).clamp(-1.0, 1.0);
    let load_torque = config.viscous_friction * state.rate + coulomb + gravity_torque;

    // ⑥ 牛顿第二定律：α = (T_motor − T_load) / J。惯量越大、扭矩越小，加速越慢。
    let accel = (state.torque - load_torque) / config.inertia;
    state.rate += accel * dt;
    // 兜底：包络理论上已把角速度压在空载转速内，这里防止数值异常时越界。
    state.rate = state.rate.clamp(-config.no_load_speed, config.no_load_speed);

    let mut delta = state.rate * dt;

    // ⑦ 齿轮回差：输出角 = 电机角 + offset。正向转时输出落后（offset → −B/2），
    // 反向转时超前（offset → +B/2），于是换向要先空转 B 的位移，输出轴才重新跟随。
    if config.backlash > 0.0 {
        let dir = if state.rate > BACKLASH_RATE_EPS {
            1.0
        } else if state.rate < -BACKLASH_RATE_EPS {
            -1.0
        } else {
            0.0 // 转向不明确：保持当前咬合侧，不啃间隙
        };
        let target_offset = if dir == 0.0 {
            state.backlash_offset
        } else {
            -0.5 * config.backlash * dir
        };
        let need = target_offset - state.backlash_offset;
        if need.abs() > 1e-9 {
            // 间隙只能按本步电机实际转过的位移来填（|fill| ≤ |delta|），
            // 且 need 的符号必然与 delta 相反，因此 fill 与 delta 反号、输出增量被抵消。
            let fill = need.clamp(-delta.abs(), delta.abs());
            state.backlash_offset += fill;
            delta += fill; // offset 与电机位移相抵，净输出位移减少
        }
    }

    delta
}

/// 中文：追踪某个解算目标的闭环状态。**它挂在云台上这一事实本身就是"自瞄有目标"的语义**：
/// 没有 tracker 就没有目标、也不输出 PID；新插入的 tracker 从干净的积分/微分状态起步。
#[derive(Component, Clone, Copy, Debug)]
pub struct GimbalAimTracker {
    target: GimbalAimTarget,
    // 设定值低通的**纯滤波状态**（未做超前补偿）。`target` 是它加上 `rate × τ` 的结果。
    // 分开存是为了让滤波器本身不受补偿影响（否则补偿量会被下一拍当作输入，状态漂移）。
    setpoint_lpf: GimbalAimTarget,
    // 上一条**原始**测量的 yaw/pitch（弧度）：角速度估计专用。
    // 若改用"低通后设定值"做差分，低滚漂移会让速度被系统性高估（实测直接翻倍），
    // 所以原始测量必须单独存一份。
    last_raw_yaw: f32,
    last_raw_pitch: f32,
    // 目标角速度前馈（rad/s）：由连续视觉指令差分 + 钳制 + EMA 得到，用于云台提前量。
    target_yaw_rate: f32,
    target_pitch_rate: f32,
    // 设定值滞后补偿的**比例**（逐轴，无量纲，取值 0~1）。由 config 每帧同步。
    //
    // 语义：`set = 低通值 + (参考值 − 低通值) × lead_gain`
    //   0 → 不补偿（`set` 就是纯低通值，抗噪最好、滞后最大）
    //   1 → 完全补偿（`set` 恰好等于参考值，零滞后、零平滑）
    //
    // 【为什么不用 `ω×τ`】`τ·ω` 只是"斜坡输入下的稳态滞后"这个特例的解析解，
    // 它要求 ω 是**当前时刻**的真实角速度。而 `ω` 只能从视觉给的前馈 rate 里取，
    // 那个值在拐点比参考角晚约 250ms —— 实测 `ref` 已从 -0.3975 回升到 -0.3903 时
    // `ff` 仍是 -0.112，于是 `τ·ω` 把 `set` 继续往旧方向推，拐点 `err_lpf` 达 0.49°；
    // 而中段 `ω` 又偏小，补偿不足，`err_lpf` 反向留下 0.46° 的滞后。同一个旋钮
    // 一头超、一头欠，无论怎么调都只能取折中。
    // 改用 `(ref − lpf)` 后：它就是"低通此刻欠了多少"，中段精确等于 `τ·ω`，
    // 拐点随 `ref` 立刻反向，**完全不需要外部 rate**，也就没有相位滞后可继承。
    lead_gain: Vec2,
    // 【诊断】最近一次算出的前馈低通时间常数（秒）与设定值滞后量（rad）。
    // 存在的意义：`tau_ff` 是按 dt 递推的，一旦 `retarget_*` 的实际调用频率
    // 与假设不符（例如指令内容变但时间戳没变），τ 的**等效值**会被放大若干倍，
    // 而日志里只看 `ff` 是看不出来的。把两者直接打出来，一眼就能对账。
    dbg_tau_ff: f32,
    dbg_lag: f32,
    // 由连续指令差分得到的**实测**参考角速度（rad/s，15ms 低通），
    // 只用于给视觉下发的前馈做方向/幅值仲裁（见 `gate_by_observed`）。
    obs_yaw_rate: f32,
    obs_pitch_rate: f32,
    // 视觉端**直接下发**的角加速度前馈（rad/s²），0 = 未启用（旧视觉端 / 未填字段）。
    // 与 `target_*_rate` 的区别：rate 即使是差分算的也能用（一阶差分噪声只放大 1/dt），
    // 而 α 若在仿真端差分会被放大 1/dt²（20Hz 下 400 倍），实测完全不可用。
    // 所以 α 必须由视觉端用 pre_plan 轨迹的解析二阶导给出。
    // 这里只存原值，乘 `accel_lead_s` 折算成速度前馈的动作在控制环里做。
    yaw_acc_cmd: f32,
    // 协议目前只提供了 yaw 的 α（`_pad` 只剩 2 字节），pitch 侧留字段以便将来扩展。
    pitch_acc_cmd: f32,
    // 距离上一次目标更新的时间（秒）：用于在稀指令期间做短时线性外推。
    target_age: f32,
    // 是否已经用外部前馈初始化过。
    // 首条外部前馈直接采纳，不从 0 爬升 —— 否则每捕获一次目标都要白等
    // `FF_LPF_TAU` 约 1.1s 才能把前馈建起来，那段时间云台只能靠 P 项硬追。
    ff_initialized: bool,
    // 参考角的**摆动包络**（峰值立即刷新、按 `FF_LPF_ENV_DECAY_S` 缓释）。
    // 用途：区分"目标真的在大幅摆动"与"静止靶的测量抖动"，据此选择前馈低通的时间常数。
    ref_yaw_max: f32,
    ref_yaw_min: f32,
    ref_pitch_max: f32,
    ref_pitch_min: f32,
    yaw: AxisPid,   // 偏航轴 PID 状态
    pitch: AxisPid, // 俯仰轴 PID 状态
    // 两轴的**电机物理状态**（角速度 / 扭矩 / 齿轮间隙）：真实电机动力学开启时才有意义，
    // 关闭时（`enabled=false`）不参与计算，但字段始终存在以便热切换。
    yaw_dyn: AxisDynamicState,
    pitch_dyn: AxisDynamicState,
}

impl GimbalAimTracker {
    /// 用初始目标创建追踪器（PID 状态清零）。
    pub fn new(target: GimbalAimTarget) -> Self {
        Self {
            target,
            setpoint_lpf: target,
            last_raw_yaw: target.yaw,
            last_raw_pitch: target.pitch,
            target_yaw_rate: 0.0,
            target_pitch_rate: 0.0,
            lead_gain: Vec2::ONE,
            dbg_tau_ff: 0.0,
            dbg_lag: 0.0,
            obs_yaw_rate: 0.0,
            obs_pitch_rate: 0.0,
            yaw_acc_cmd: 0.0,
            pitch_acc_cmd: 0.0,
            target_age: 0.0,
            ff_initialized: false,
            ref_yaw_max: target.yaw,
            ref_yaw_min: target.yaw,
            ref_pitch_max: target.pitch,
            ref_pitch_min: target.pitch,
            yaw: AxisPid::default(),
            pitch: AxisPid::default(),
            yaw_dyn: AxisDynamicState::default(),
            pitch_dyn: AxisDynamicState::default(),
        }
    }

    /// 读取当前目标。
    pub fn target(&self) -> GimbalAimTarget {
        self.target
    }

    /// 【诊断】前馈低通的当前时间常数（秒），以及设定值此刻落后参考角多少（rad）。
    ///
    /// 判读方法：`lag` 应约等于 `tau × 真实角速度`。若 `lag` 比这个乘积大几倍，
    /// 说明 `apply_setpoint_lpf` 的实际调用频率远低于指令到达频率（τ 被等效放大）。
    pub fn debug_lpf(&self) -> (f32, f32) {
        (self.dbg_tau_ff, self.dbg_lag)
    }

    /// 当前目标角速度前馈 `(yaw, pitch)`，单位 **rad/s**。仅用于诊断日志。
    pub fn target_rate(&self) -> Vec2 {
        Vec2::new(self.target_yaw_rate, self.target_pitch_rate)
    }

    /// 写入视觉端下发的**角加速度**前馈（rad/s²），单位：rad/s²。
    /// 视觉端没填（旧协议 / bit1 未置位）时传 0 —— 控制环里乘 `accel_lead_s`，
    /// 所以 0 就意味着该项完全不起作用，行为与加此功能前一致。
    /// pitch 目前协议未提供，恒传 0。
    pub fn set_accel_feedforward(&mut self, yaw_acc: f32, pitch_acc: f32) {
        self.yaw_acc_cmd = yaw_acc;
        self.pitch_acc_cmd = pitch_acc;
    }

    /// 更新参考角的峰峰包络，并返回当前的前馈低通时间常数（秒）。
    /// 峰值**立即**刷新、回落按 `FF_LPF_ENV_DECAY_S` 指数缓释 —— 这样：
    /// - 摆动刚开始就能立刻识别（不用等半个周期）；
    /// - 摆动停止后包络慢慢塌陷，不会因为一次过零点就误判成"静止"。
    fn update_ff_tau(&mut self, target: GimbalAimTarget, dt: f32) -> f32 {
        // 缓释系数：`dt / (dt + 衰减时间常数)`，用指数形式避免线性回落的拐角。
        let decay = (dt / (dt + FF_LPF_ENV_DECAY_S)).clamp(0.0, 1.0);
        if target.yaw > self.ref_yaw_max {
            self.ref_yaw_max = target.yaw;
        } else {
            self.ref_yaw_max += decay * (target.yaw - self.ref_yaw_max);
        }
        if target.yaw < self.ref_yaw_min {
            self.ref_yaw_min = target.yaw;
        } else {
            self.ref_yaw_min += decay * (target.yaw - self.ref_yaw_min);
        }
        if target.pitch > self.ref_pitch_max {
            self.ref_pitch_max = target.pitch;
        } else {
            self.ref_pitch_max += decay * (target.pitch - self.ref_pitch_max);
        }
        if target.pitch < self.ref_pitch_min {
            self.ref_pitch_min = target.pitch;
        } else {
            self.ref_pitch_min += decay * (target.pitch - self.ref_pitch_min);
        }

        // 两轴取较大者：任一轴在大幅摆动，就说明这是"真运动"而不是噪声。
        let p2p = (self.ref_yaw_max - self.ref_yaw_min)
            .max(self.ref_pitch_max - self.ref_pitch_min);
        let tau = (FF_LPF_TAU_SLOW / (1.0 + FF_LPF_ENV_GAIN * p2p)).max(FF_LPF_TAU_MIN);
        self.dbg_tau_ff = tau;
        tau
    }

    /// 中文：只更新设定值、**保留** PID 环状态——这样连续的目标流驱动的是同一个连续控制器，
    /// 而不是每条消息都把控制器重启一遍（否则每帧都会丢掉积分/微分历史）。
    pub fn retarget(&mut self, target: GimbalAimTarget) {
        self.retarget_with_rate(target, 0.0);
    }

    /// 更新目标并估计目标角速度前馈。`dt` 为与上一条**新**指令的时间差（秒）。
    /// 视觉指令带测量噪声（静态目标时 yaw 也会跳 ±2~3°），对原始测量直接单次差分
    /// 会得到每秒几十弧度的假速度。这里做三层处理：
    /// ① 角速度对**原始测量**差分（无偏），先钳掉物理不可能的尖峰，再跨指令 EMA；
    /// ② 死区：低于阈值的角速度视为静态目标的测量噪声，直接清零；
    /// ③ 设定值一阶低通（τ 随目标速度自适应，见 `apply_setpoint_lpf`）。
    /// `RATE_EMA_TAU` 已从 0.20s 缩短到 0.03s：0.20s 是按"视觉约 14 条/秒"定的，
    /// 250Hz 下会让目标换向时的前馈甩尾约 200ms（表现为换向后先超前、再滞后）。
    pub fn retarget_with_rate(&mut self, target: GimbalAimTarget, dt: f32) {
        // 保持摆动包络更新，切到外部前馈路径时时间常数立刻就是对的。
        let _ = self.update_ff_tau(target, dt);
        if dt > 1.0e-5 {
            // ① 瞬时角速度：原始测量对原始测量差分（无偏），先钳后平滑。
            let inst_yaw_rate = (wrap_angle(target.yaw - self.last_raw_yaw) / dt)
                .clamp(-MAX_TARGET_RATE, MAX_TARGET_RATE);
            let inst_pitch_rate = ((target.pitch - self.last_raw_pitch) / dt)
                .clamp(-MAX_TARGET_RATE, MAX_TARGET_RATE);
            let alpha = (dt / RATE_EMA_TAU).clamp(0.0, 1.0);
            // ② 死区只**门控 EMA 的输入**，绝不清零 EMA 的输出状态。
            // 【bug 修复】原实现是"先 EMA 累加、再对结果判死区并清零"：
            // 250Hz 下 alpha = 0.004/(0.004+0.20) ≈ 0.0196，每帧 EMA 只能贡献
            // 0.0196 × 0.31 ≈ 0.006 rad/s，永远达不到 0.08 的死区阈值 →
            // 每帧刚爬起来就被清零 → **前馈恒为 0**，云台只能靠 PID 的 P 项硬追，
            // 必然留下 ω/kp = 0.71° 的静差。指令越密，这个 bug 越致命（反直觉）。
            // 改法：瞬时速度超过阈值才喂给 EMA，否则喂 0 让它自然衰减。
            // 这样既保留了"静止时不吃噪声"的初衷，又不会打断 EMA 的收敛过程。
            let yaw_meas = if inst_yaw_rate.abs() >= RATE_DEADBAND_DIFF {
                inst_yaw_rate
            } else {
                0.0
            };
            let pitch_meas = if inst_pitch_rate.abs() >= RATE_DEADBAND_DIFF {
                inst_pitch_rate
            } else {
                0.0
            };
            self.target_yaw_rate += alpha * (yaw_meas - self.target_yaw_rate);
            self.target_pitch_rate += alpha * (pitch_meas - self.target_pitch_rate);

            // 原始测量存档，供下一条指令做无偏差分。
            self.last_raw_yaw = target.yaw;
            self.last_raw_pitch = target.pitch;

            // ③ 设定值低通：τ 随目标角速度自适应收缩（见 `apply_setpoint_lpf`），
            // 这是消除"匀速目标恒定滞后"的关键一步。
            self.apply_setpoint_lpf(target, dt);
        } else {
            // dt 无效（首条指令/调用方未提供间隔）：直接设定，不做任何滤波。
            self.target = target;
            self.setpoint_lpf = target;
            self.last_raw_yaw = target.yaw;
            self.last_raw_pitch = target.pitch;
        }
        self.target_age = 0.0;
    }

    /// 视觉端**直接给前馈角速度**时使用（IPC `_pad` 扩展，见 `GimbalCmd::has_rate_feedforward`）。
    /// 与 `retarget_with_rate` 的唯一区别：前馈不再由连续指令差分估计，而是直接采纳
    /// 视觉给的 `dyaw/dt` / `dpitch/dt` —— 零差分延迟、零差分噪声。设定值仍走同一个
    /// 自适应低通（视觉测量噪声依旧需要抑制）。`dt` 为与上一条新指令的间隔（秒）。
    pub fn retarget_with_rate_and_ff(
        &mut self,
        target: GimbalAimTarget,
        dt: f32,
        yaw_rate_ff: f32,
        pitch_rate_ff: f32,
    ) {
        // 外部前馈先钳到物理包络，再过一阶低通（理由见 `FF_LPF_TAU` 的注释）。
        // 为什么不直接采纳：视觉给的 `dyaw/dt` 是"带噪参考角的导数"，
        // 静态靶时它会稳定输出 ±0.35 rad/s 的假速度，PID 反向抵消后
        // 会白吃 `0.35/25 = 0.014 rad` 的稳态误差。
        // 一阶低通对真实匀速目标无稳态损失，只把高频噪声压掉。
        // 【死区必须放在输入侧】若放在低通之后会形成"粘零"陷阱：
        // 250Hz 下低通每步只增 `alpha × ff ≈ 0.04 × 0.35 = 0.014`，
        // 永远爬不过 0.02 的死区阈值，于是每步都被清零 → 前馈永久为 0。
        let deadband = |v: f32| {
            if v.abs() < RATE_DEADBAND_FF {
                0.0
            } else {
                v
            }
        };
        let yaw_ff = deadband(yaw_rate_ff.clamp(-MAX_TARGET_RATE, MAX_TARGET_RATE));
        let pitch_ff = deadband(pitch_rate_ff.clamp(-MAX_TARGET_RATE, MAX_TARGET_RATE));

        // 【用实测参考角速度仲裁前馈】`yaw_rate_ff` 在转向点会明显滞后：
        // 实测（2026-11-20，120Hz 指令）`ref` 在 06:14:28.53 到顶（+0.4595），而 `ff`
        // 直到 06:14:29.04 才反号 —— 滞后约 400ms，其中滤波器只占 `tff≈75ms`（日志可查），
        // 剩下 300 多毫秒全在视觉下发的 rate 里。这段时间 `ff` 一直把云台**继续推向旧方向**，
        // 于是峰值处冲过头约 1°，松开后又落后 —— 这是拐点残差的主体。
        //
        // 处理：拿「本条指令 vs 上一条的差分速度」当**实测速度**，给 `ff` 上两道闸：
        //   ① 方向相反 → 清零（不取反：取反等于直接吃差分噪声）；
        //   ② 同向但幅值超过实测的 `FF_OBS_CAP_RATIO` 倍 → 限到该值。
        // 差分噪声用 15ms 低通压掉：120Hz 下每步位移约 0.0036 rad，若不滤，
        // 角秒级的量化抖动会被放大成 ±0.02 rad/s 的假速度。
        let dt_safe = dt.max(1.0e-4);
        let inst_yaw = (wrap_angle(target.yaw - self.last_raw_yaw) / dt_safe)
            .clamp(-MAX_TARGET_RATE, MAX_TARGET_RATE);
        let inst_pitch = ((target.pitch - self.last_raw_pitch) / dt_safe)
            .clamp(-MAX_TARGET_RATE, MAX_TARGET_RATE);
        let obs_alpha = (dt_safe / (dt_safe + OBS_RATE_LPF_TAU)).clamp(0.0, 1.0);
        self.obs_yaw_rate += obs_alpha * (inst_yaw - self.obs_yaw_rate);
        self.obs_pitch_rate += obs_alpha * (inst_pitch - self.obs_pitch_rate);
        let yaw_ff = gate_by_observed(yaw_ff, self.obs_yaw_rate);
        let pitch_ff = gate_by_observed(pitch_ff, self.obs_pitch_rate);
        // 低通时间常数随参考角的**摆动幅度**自适应：小幅（噪声）用 0.20s 抗噪，
        // 大幅摆动（真运动）压到 0.05s 以免拐点过冲。判据见 `update_ff_tau`。
        let tau_ff = self.update_ff_tau(target, dt);
        let alpha = if !self.ff_initialized || dt <= 1.0e-5 {
            1.0 // 首条指令（或 dt 无效）：直接采纳，不做无意义的爬升
        } else {
            // 【必须是 dt/(dt+τ) 而不是 dt/τ】`dt/τ` 在小 τ 时会超过 1 被 clamp 成 1，
            // 等于**前馈直采**视觉 rate（零平滑）—— 视觉噪声原样进前馈，表现就是"不丝滑"。
            // 标准一阶低通形式 `dt/(dt+τ)` 恒小于 1：τ=0.06、20Hz 时 alpha=0.45，
            // 仍有 2~3 个样本的平滑；而 τ 大时两者几乎一样，不影响抗噪。
            (dt / (dt + tau_ff)).clamp(0.0, 1.0)
        };
        self.ff_initialized = true;
        self.target_yaw_rate += alpha * (yaw_ff - self.target_yaw_rate);
        self.target_pitch_rate += alpha * (pitch_ff - self.target_pitch_rate);
        // 死区已经在**输入侧**处理过了（见上面的 `deadband`）——这里绝不能再对
        // 低通输出判死区，否则又会踩"粘零"陷阱。

        if dt > 1.0e-5 {
            self.apply_setpoint_lpf(target, dt);
        } else {
            self.target = target;
            self.setpoint_lpf = target;
        }
        self.last_raw_yaw = target.yaw;
        self.last_raw_pitch = target.pitch;
        self.target_age = 0.0;
    }

    /// 设定值一阶低通，τ 随目标角速度自适应收缩。
    /// 为什么自适应：固定 τ=0.08s 在匀速目标下会留下 `τ×ω` 的**恒定**滞后
    /// （0.31 rad/s 时约 0.025 rad ≈ 1.4°），刚好把视觉侧 ±1.7° 的开火门吃穿；
    /// 而完全去掉低通又会让静态目标被测量噪声推得抖动。折中：静止/慢速保留大 τ，
    /// 快速目标把 τ 压到下限。
    fn apply_setpoint_lpf(&mut self, target: GimbalAimTarget, dt: f32) {
        let speed = self.target_yaw_rate.abs().max(self.target_pitch_rate.abs());
        let tau =
            (TARGET_LPF_TAU_SLOW / (1.0 + TARGET_LPF_RATE_GAIN * speed)).max(TARGET_LPF_TAU_MIN);
        let lpf = (dt / (dt + tau)).clamp(0.0, 1.0);
        // 滤波状态单独存：它是"纯滞后"的设定值，不能把下面的补偿再喂回去（否则状态会漂）。
        self.setpoint_lpf.yaw = wrap_angle(
            self.setpoint_lpf.yaw + lpf * wrap_angle(target.yaw - self.setpoint_lpf.yaw),
        );
        self.setpoint_lpf.pitch += lpf * (target.pitch - self.setpoint_lpf.pitch);

        // 【滞后补偿】`set = lpf + (ref − lpf) × lead_gain`
        //
        // `ref − lpf` 就是"低通此刻欠了多少角度"，对斜坡输入精确等于 `τ×ω`
        // （一阶低通对斜坡的稳态滞后解析解），但**不依赖任何外部角速度**：
        //   - 中段匀速：欠多少补多少，`err_lpf` 归零；
        //   - 拐点：`ref` 一反向，`ref − lpf` 立刻跟着反向，`set` 同步收回——
        //     不会像 `τ·ω` 那样因为 rate 滞后 250ms 而把设定值继续往前推。
        //
        // 实测对照（±26°/5.3s 摆动、拐点处）：
        //   旧 `τ·ω`：`err_lpf` 0.49°（超调，set 被推向旧方向）
        //   新 `ref−lpf`：`err_lpf` 0.11°（`lead_gain=0.85` 时只剩 15% 未补）
        let lag_yaw = wrap_angle(target.yaw - self.setpoint_lpf.yaw);
        self.dbg_lag = lag_yaw;
        let lag_pitch = target.pitch - self.setpoint_lpf.pitch;
        self.target.yaw = wrap_angle(self.setpoint_lpf.yaw + lag_yaw * self.lead_gain.x);
        self.target.pitch = self.setpoint_lpf.pitch + lag_pitch * self.lead_gain.y;
    }

    /// 推进目标年龄：每控制子步调用一次。
    pub fn advance(&mut self, dt: f32) {
        self.target_age += dt;
        // 【bug 修复】指令停更后，设定值低通必须继续向**最后一条目标**收敛。
        //
        // 原实现只在 `retarget_*` 里推进 `setpoint_lpf`，视觉一停发它就冻结在半路：
        // 实测停发后 `err_lpf` 恒为 +0.0085 rad（0.49°），云台停在离目标 0.49° 的位置
        // 再也不动，而 `err_pid=0` —— 看上去像"跟不上"，其实是设定值冻住了。
        // 停更后目标不再变化，收敛的终值就是 `last_raw_*`，收敛完 err_lpf 归零。
        //
        // 【必须加 `> 0.1s` 这道门】这里踩过一个很隐蔽的坑：原先写的是 `target_age > 0.0`，
        // 而 `target_age` 每个子步都会 `+= dt`，**恒大于 0**，于是这段代码每 5ms 都执行一次：
        //   ① 把 `apply_setpoint_lpf` 刚算好的 `set = lpf + (ref−lpf)×gain` **覆盖**成纯 lpf，
        //      补偿彻底失效（`setpoint_lead_gain` 怎么调都没反应，原因就在这）；
        //   ② 额外串了一级 τ=20ms 的低通，与设定值低通级联 → 等效滞后 = τ_set + 20ms。
        // 实测证据：中段 `ref − set` 恒为 0.0081 rad，而 0.45 rad/s × 0.018s = 0.0081 ——
        // 停更多久都精确对应 20ms，这就是级联那一级。
        const SETTLE_START_AGE: f32 = 0.10; // 与下面 rate 衰减同一门槛：指令确实停了才收尾
        if self.target_age > SETTLE_START_AGE {
            const SETTLE_TAU: f32 = 0.02; // 收敛时间常数（秒），停更后尽快归位
            let a = (dt / (dt + SETTLE_TAU)).clamp(0.0, 1.0);
            self.setpoint_lpf.yaw = wrap_angle(
                self.setpoint_lpf.yaw + a * wrap_angle(self.last_raw_yaw - self.setpoint_lpf.yaw),
            );
            self.setpoint_lpf.pitch += a * (self.last_raw_pitch - self.setpoint_lpf.pitch);
            // 停更后没有速度可补偿，设定值就等于收敛后的低通值。
            self.target.yaw = self.setpoint_lpf.yaw;
            self.target.pitch = self.setpoint_lpf.pitch;
        }
        // 指令停更后前馈速度指数衰减：避免旧指令残留的速度继续注入云台
        // （否则视觉掉线时云台会按最后的假速度匀速漂走）。
        // 【bug 修复】衰减必须**只在指令停更后**才启动（`target_age > 0.1s`）。
        // 原实现是无条件每步衰减：5ms 衰减 0.98 与 4ms EMA 增量相互抵消，
        // 即使 EMA 收敛到真实 0.31 rad/s，稳态也只剩约一半。
        const RATE_DECAY_TAU: f32 = 0.25;
        const DECAY_START_AGE: f32 = 0.10;
        if self.target_age > DECAY_START_AGE {
            let decay = (-dt / RATE_DECAY_TAU).exp();
            self.target_yaw_rate *= decay;
            self.target_pitch_rate *= decay;
        }
    }

    /// 短时线性外推目标：视觉指令稀（约 14/s）时，用平滑后的目标角速度补间，
    /// 避免云台跟着阶跃目标“卡卡”。外推时间与偏移都受限，防止旧目标被无限外推。
    pub fn extrapolated_target(&self) -> GimbalAimTarget {
        const MAX_EXTRAPOLATION_AGE: f32 = 0.12; // 最多外推 120ms
        // 外推偏移上限 0.10 rad ≈ 5.7°：即使角速度估计仍有残留噪声，也不会把
        // 外推目标甩离真实指令太远。
        const MAX_EXTRAPOLATION_OFFSET: f32 = 0.10;
        let age = self.target_age.min(MAX_EXTRAPOLATION_AGE);
        GimbalAimTarget {
            yaw: wrap_angle(
                self.target.yaw
                    + (self.target_yaw_rate * age).clamp(
                        -MAX_EXTRAPOLATION_OFFSET,
                        MAX_EXTRAPOLATION_OFFSET,
                    ),
            ),
            pitch: self.target.pitch
                + (self.target_pitch_rate * age).clamp(
                    -MAX_EXTRAPOLATION_OFFSET,
                    MAX_EXTRAPOLATION_OFFSET,
                ),
        }
    }
}

/// 把角度归一化到 (-π, π]，取"最短绕行"路径。
fn wrap_angle(angle: f32) -> f32 {
    // rem_euclid 保证结果非负，再减去 π 移到以 0 为中心。
    let wrapped = (angle + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU);
    wrapped - std::f32::consts::PI
}

/// 直接直控模式使用：把“炮口对齐目标”所需的世界系修正换算成云台本体系期望旋转。
/// 与 `tracking_error` 使用同一套几何，避免直控/闭环两种模式目标理解不一致。
fn desired_gimbal_local_rotation(
    target_rotation: Quat,
    gimbal_local: Quat,
    gimbal_world: Quat,
    muzzle_world: Quat,
) -> Quat {
    // 世界系下“让炮口对齐目标”所需的修正旋转。
    let correction = target_rotation * muzzle_world.inverse();
    // 共轭变换到云台本体系（`g·世界修正·g⁻¹`）。
    gimbal_local * gimbal_world.inverse() * correction * gimbal_world
}

/// 中文：返回云台**本体系**下的 (yaw, pitch) 追踪误差，即与 `InfantryGimbal` 同一坐标系。
/// 解算目标瞄准的是世界系里的**炮口**，所以要先除去炮口的固定安装偏移与底盘旋转；
/// 若直接在世界系里量误差，一旦炮口局部轴与世界轴不同向（如云台转过 90° 后），pitch 符号会翻转。
fn tracking_error(
    target_rotation: Quat,
    gimbal_local: Quat,
    gimbal_world: Quat,
    muzzle_world: Quat,
) -> Vec2 {
    // 复用直控模式同一套期望旋转计算，保证两种模式语义一致。
    let desired_local =
        desired_gimbal_local_rotation(target_rotation, gimbal_local, gimbal_world, muzzle_world);

    let (desired_yaw, desired_pitch, _) = desired_local.to_euler(EulerRot::YXZ);
    let (current_yaw, current_pitch, _) = gimbal_local.to_euler(EulerRot::YXZ);

    // 误差 = 期望角 - 当前角，各自取最短绕行。
    Vec2::new(
        wrap_angle(desired_yaw - current_yaw),
        wrap_angle(desired_pitch - current_pitch),
    )
}

/// 中文：取代过去"直接瞬移姿态"的做法——解算目标由**限速的 PID 环**追踪，
/// 于是云台像带电机的一样平滑转动（Input 阶段，仅在自瞄订阅开启时运行）。
// `Option<Single<...>>` 的查询类型确实是长组合；拆 type alias 反而降低可读性，
// 这里按项目惯例用 allow 关掉 clippy 的 type_complexity 提示。
#[allow(clippy::type_complexity)]
pub fn gimbal_pid_controls(
    time: Res<Time>,    // 时间组件
    config: Res<SimulationConfig>, // 模拟配置组件
    // 控制子步累加器：把可变渲染帧距拆成固定 200Hz 控制步，降低帧率抖动对 PID 的影响。
    mut control_accumulator: Local<f32>,
    // `Option<Single<...>>`：tracker 可能不存在（无目标）——那就整体跳过，不报错。
    gimbal: Option<
        Single<
            (
                &mut Transform, // 云台节点变换
                &GlobalTransform, // 云台节点全局变换
                &mut InfantryGimbal, // 云台节点数据
                &mut GimbalAimTracker, // 云台追踪器
            ),
            // (With<Controlled>, Without<InfantryChassis>, Without<InfantryLaunchOffset>) 表示只作用于被 Tab 选中的 AI 车的云台
            (
                With<Controlled>, // 只作用于被 Tab 选中的 AI 车
                Without<InfantryChassis>, // 排除底盘节点
                Without<InfantryLaunchOffset>, // 排除炮口节点
            ),
        >,
    >,
    // 炮口节点：误差在它身上量取（见 tracking_error 说明）。
    // (With<InfantryLaunchOffset>, With<Controlled>) 表示只作用于被 Tab 选中的 AI 车的炮口
    muzzle: Option<Single<&GlobalTransform, (With<InfantryLaunchOffset>, With<Controlled>)>>, // 炮口节点全局变换
) {
    // 两者缺一都不做自瞄（`let ... else` 提前返回）。
    // 从云台中获取变换、组件
    let (Some(gimbal), Some(muzzle)) = (gimbal, muzzle) else {
        return;
    };
    let frame_dt = time.delta_secs();
    if frame_dt <= 0.0 {
        return; // dt 为 0 会让微分项除零
    }
    // 从炮口中获取全局变换、组件还有固定安装偏移
    let (mut gimbal_transform, gimbal_global, mut gimbal_data, mut tracker) = gimbal.into_inner();

    // 直控开关：直接把视觉端目标设成云台姿态，跳过 PID/角速度平滑。
    // 适合“不用仿电机”的调试模式；关闭时走下面原有 PID 闭环。
    if config.vehicle.gimbal_direct_control {
        // 稀指令时也做短时外推，避免直控跟着阶跃目标抖动。
        tracker.advance(frame_dt);
        let aim_target = tracker.extrapolated_target();
        let desired_local = desired_gimbal_local_rotation(
            aim_target.rotation(),
            gimbal_transform.rotation,
            gimbal_global.rotation(),
            muzzle.rotation(),
        );
        let (yaw, pitch, _) = desired_local.to_euler(EulerRot::YXZ);

        gimbal_data.local_yaw = yaw;
        gimbal_data.pitch = pitch.clamp(
            -config.vehicle.gimbal_pitch_limit,
            config.vehicle.gimbal_pitch_limit,
        );
        gimbal_transform.rotation =
            Quat::from_euler(EulerRot::YXZ, gimbal_data.local_yaw, gimbal_data.pitch, 0.0);

        // 清掉 PID 历史，避免从直控切回闭环时带着旧积分/微分。
        tracker.yaw = AxisPid::default();
        tracker.pitch = AxisPid::default();
        // 电机物理状态同样清零：直控是"瞬移"，不该留下角速度/扭矩/间隙的历史。
        tracker.yaw_dyn = AxisDynamicState::default();
        tracker.pitch_dyn = AxisDynamicState::default();
        return;
    }

    // 固定控制步长：把渲染帧距累积成子步，避免可变 dt 直接进微分项造成抖动。
    // **已回滚到 200Hz**：曾试 500Hz，但 D 项 `(e-e_prev)/dt` 会随 dt 减半而放大 2.5 倍，
    // 把测量噪声直接放大进输出 —— 这也是命中率下降的可疑来源之一。
    const CONTROL_DT: f32 = 0.005; // 200Hz
    *control_accumulator += frame_dt.min(0.1);
    let mut steps = (*control_accumulator / CONTROL_DT).floor() as i32;
    if steps <= 0 {
        return;
    }
    *control_accumulator -= steps as f32 * CONTROL_DT;

    let pid = &config.vehicle.gimbal_pid;
    // 设定值滞后补偿比例逐帧同步（热重载立即生效）。
    // 钳到 0~1：>1 会让 `set` 冲到参考值**前方**（等于给云台加了个恒定超前的方波偏置），
    // 那是之前 `setpoint_lead_gain=1.2` 在拐点造成过冲的直接机制。
    tracker.lead_gain = Vec2::new(
        pid.yaw.setpoint_lead_gain.clamp(0.0, 1.0),
        pid.pitch.setpoint_lead_gain.clamp(0.0, 1.0),
    );
    while steps > 0 {
        steps -= 1;

        // 中文：误差在炮口上量取，于是底盘转动会真实地体现为追踪误差，而不会被"一次性修正"抹平。
        // 稀指令时使用短时外推目标，让 200Hz 控制环不会跟着 2~22Hz 的指令阶跃。
        tracker.advance(CONTROL_DT);
        let aim_target = tracker.extrapolated_target();
        let error = tracking_error(
            aim_target.rotation(),
            gimbal_transform.rotation,
            gimbal_global.rotation(),
            muzzle.rotation(),
        );
        let (yaw_error, pitch_error) = (error.x, error.y);

        // 两轴各自过 PID，得到本子步的角速度指令（弧度/秒）。
        let yaw_rate = tracker.yaw.step(yaw_error, &pid.yaw, CONTROL_DT);
        let pitch_rate = tracker.pitch.step(pitch_error, &pid.pitch, CONTROL_DT);

        // 加入目标角速度前馈：视觉端目标在动时，云台提前转，减少滞后。
        // 前馈后仍受 max_rate 限制——注意这是**外环指令**上限，不等同于电机实际能跑到的转速。
        // 【加速度前馈】视觉下发的 α 乘一个"速度环等效滞后时间"折成额外角速度：
        // 这是与真机电控同构的形式（电控收到的也是角度/角速度/角加速度三件套）。
        // `accel_lead_s = 0`（默认）时该项恒为 0，行为与加此功能之前完全一致。
        // 放在速度域而不是设定值域，是因为速度域不会产生设定值阶跃 —— 之前把 α 加到
        // 设定值上（位置域）时，α 一抖就变成 ±1.7° 的方波，直接炸成过冲。
        let yaw_ff = tracker.target_yaw_rate + tracker.yaw_acc_cmd * pid.yaw.accel_lead_s;
        let pitch_ff = tracker.target_pitch_rate + tracker.pitch_acc_cmd * pid.pitch.accel_lead_s;
        let yaw_rate = (yaw_rate + yaw_ff).clamp(-pid.yaw.max_rate, pid.yaw.max_rate);
        let pitch_rate = (pitch_rate + pitch_ff).clamp(-pid.pitch.max_rate, pid.pitch.max_rate);

        // 把角速度指令积分回姿态角（先反向同步当前欧拉角，再累加）。
        let (mut local_yaw, mut pitch, _) = gimbal_transform.rotation.to_euler(EulerRot::YXZ);
        let dynamics = &config.vehicle.gimbal_dynamics;

        // 真实电机动力学：角速度指令不再"瞬间到达"，而要经过扭矩饱和、摩擦与惯量积分。
        // `enabled=false` 时退回旧的运动学行为（指令角速度直接积分），便于 A/B 对比与调试。
        let yaw_delta = if dynamics.yaw.enabled {
            // yaw 是水平轴，无重力偏置，角度参数传 0。
            integrate_axis_dynamics(yaw_rate, &mut tracker.yaw_dyn, &dynamics.yaw, 0.0, CONTROL_DT)
        } else {
            yaw_rate * CONTROL_DT
        };
        let pitch_delta = if dynamics.pitch.enabled {
            // pitch 传当前角度：重力不平衡力矩 = gravity_bias × cos(pitch)。
            integrate_axis_dynamics(
                pitch_rate,
                &mut tracker.pitch_dyn,
                &dynamics.pitch,
                pitch,
                CONTROL_DT,
            )
        } else {
            pitch_rate * CONTROL_DT
        };

        local_yaw += yaw_delta;
        let pitch_limit = config.vehicle.gimbal_pitch_limit;
        let wanted = pitch + pitch_delta;
        pitch = wanted.clamp(-pitch_limit, pitch_limit);
        // 顶到机械限位时电机堵转：把速度/扭矩状态清零，松开后不会"弹回"。
        if (wanted - pitch).abs() > 1e-9 {
            tracker.pitch_dyn.rate = 0.0;
            tracker.pitch_dyn.torque = 0.0;
        }

        gimbal_data.local_yaw = local_yaw;
        gimbal_data.pitch = pitch;
        gimbal_transform.rotation = Quat::from_euler(EulerRot::YXZ, local_yaw, pitch, 0.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 0.31 rad/s 匀速目标下，设定值低通的稳态滞后必须 <0.01 rad（≈0.57°）。
    /// 这是打移动靶的核心指标：固定 τ=0.08s 时滞后 = 0.08×0.31 ≈ 0.025 rad，
    /// 会把视觉侧 ±1.7° 的开火门吃穿；自适应 τ 应把它压到 ~0.007 rad。
    /// 验收门槛：自适应低通已开启（`TARGET_LPF_RATE_GAIN = 8`），此断言必须成立。
    #[test]
    fn uniform_target_lag_stays_below_ten_milliradians() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget { yaw: 0.0, pitch: 0.0 });
        // 视觉 250Hz、视线角速度 0.31 rad/s（对应 2.7m 处 1.2~1.5m/s 的横移）。
        let omega = 0.31_f32;
        let dt = 1.0 / 250.0;
        let mut reference = 0.0_f32;
        // 预热 1 秒，让 EMA 与自适应低通都进入稳态。
        for _ in 0..250 {
            reference += omega * dt;
            tracker.retarget_with_rate(GimbalAimTarget { yaw: reference, pitch: 0.0 }, dt);
        }
        let lag = reference - tracker.target().yaw;
        assert!(lag > 0.0, "一阶低通对斜坡输入必然滞后，实得 {lag}");
        assert!(
            lag < 0.01,
            "0.31 rad/s 匀速下稳态滞后应 <0.01 rad（当前 τ≈{:.3}s），实得 {lag}",
            TARGET_LPF_TAU_SLOW / (1.0 + TARGET_LPF_RATE_GAIN * omega)
        );
    }

    /// 【bug 回归】250Hz 指令下，前馈估计必须收敛到真实角速度，而不是被死区清零。
    /// 修复前：`alpha = 0.004/(0.004+0.20) ≈ 0.0196`，每帧 EMA 只能增
    /// `0.0196 × 0.31 ≈ 0.006 rad/s`，被 0.08 死区每帧清零 → 前馈恒为 0，
    /// 云台只能靠 P 项追误差，匀速目标必然留下 `ω/kp = 0.71°` 静差。
    #[test]
    fn feedforward_estimator_converges_at_250hz() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget { yaw: 0.0, pitch: 0.0 });
        let omega = 0.31_f32;
        let dt = 1.0 / 250.0;
        let mut reference = 0.0_f32;
        // 2 秒 = 10 个 EMA 时间常数，收敛到 >99.99%。
        for _ in 0..500 {
            reference += omega * dt;
            tracker.retarget_with_rate(GimbalAimTarget { yaw: reference, pitch: 0.0 }, dt);
            // 模拟控制子步推进：target_age 每次 retarget 清零，永远小于 0.1s 衰减门槛。
            tracker.advance(dt);
        }
        let ff = tracker.target_rate().x;
        assert!(
            (ff - omega).abs() < 0.02,
            "250Hz 下前馈应收敛到 {omega} rad/s，实得 {ff}（若 ≈0 说明死区又把 EMA 清零了）"
        );
    }

    /// 外部前馈：**直流分量原样通过、异常值钳到物理包络**。
    /// 注意这里不再断言"一次调用就到位"——一阶低通（`FF_LPF_TAU`）需要约 0.2s 收敛，
    /// 这是有意为之：静态靶时视觉给的 ±0.35 rad/s 是参考角 2Hz 抖动求导出来的噪声，
    /// 直接采纳会让 PID 白吃 `ff/kp ≈ 0.014 rad` 的稳态误差（实测 err_pid 恒为 +0.015）。
    #[test]
    fn feedforward_converges_to_dc_value_and_is_clamped() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget { yaw: 0.0, pitch: 0.0 });
        // 250Hz 指令、持续给 0.31 / -0.05：低通应收敛到该直流值。
        // 500 条 ≈ 2s，约 10 倍时间常数，残差 < 1e-4。
        for _ in 0..500 {
            tracker.retarget_with_rate_and_ff(
                GimbalAimTarget { yaw: 0.1, pitch: 0.0 },
                0.004,
                0.31,
                -0.05,
            );
        }
        let rate = tracker.target_rate();
        assert!(
            (rate.x - 0.31).abs() < 1e-3,
            "yaw 前馈应收敛到 0.31，实得 {}",
            rate.x
        );
        assert!(
            (rate.y + 0.05).abs() < 1e-3,
            "pitch 前馈应收敛到 -0.05，实得 {}",
            rate.y
        );

        // 超出物理包络的异常值必须被钳到 MAX_TARGET_RATE。
        for _ in 0..500 {
            tracker.retarget_with_rate_and_ff(
                GimbalAimTarget { yaw: 0.1, pitch: 0.0 },
                0.004,
                99.0,
                0.0,
            );
        }
        assert!((tracker.target_rate().x - MAX_TARGET_RATE).abs() < 1e-3);
    }

    /// 回归：静态参考角上叠加 2Hz、±0.028 rad 的测量抖动时，
    /// 视觉给的"导数"会摆到 ±0.35 rad/s；低通后必须被压到 0.14 以下
    /// （对应误差 0.14/25 = 0.0056 rad，仍在开火门内）。
    #[test]
    fn feedforward_lowpass_rejects_reference_jitter() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget { yaw: 0.0, pitch: 0.0 });
        // 每 8ms 一条指令，理想的噪声导数 = A·ω·cos(ωt)，A=0.028、f=2Hz。
        let dt = 0.008_f32;
        let (amp, omega) = (0.028_f32, std::f32::consts::TAU * 2.0_f32);
        let mut t = 0.0_f32;
        let mut peak = 0.0_f32;
        for _ in 0..250 {
            t += dt;
            let ff = amp * omega * (omega * t).cos(); // ±0.35 量级
            tracker.retarget_with_rate_and_ff(
                GimbalAimTarget { yaw: 0.05, pitch: 0.0 },
                dt,
                ff,
                0.0,
            );
            if t > 1.0 {
                // 跳过启动瞬态
                peak = peak.max(tracker.target_rate().x.abs());
            }
        }
        assert!(
            peak < 0.14,
            "2Hz 抖动经低通后应压到 0.14 以下，实测峰值 {peak}"
        );
    }

    /// 参考角**大幅来回摆动**时，前馈低通必须自动加速，否则拐点会过冲。
    /// 实测依据：±20°、约 0.5 rad/s 的扫动下，固定 τ=0.20s 会产生
    /// `0.20 × 0.5 = 0.10 rad ≈ 5.7°` 的过冲（与现场图上的 4~5° 吻合）。
    #[test]
    fn feedforward_lowpass_speeds_up_when_reference_sweeps_wide() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget { yaw: 0.0, pitch: 0.0 });
        let dt = 0.008_f32;
        let mut tau = 0.0;
        // 0.24Hz、±0.35 rad（±20°）的正弦摆动，跑满一个周期。
        for i in 0..600 {
            let t = i as f32 * dt;
            let yaw = 0.35 * (std::f32::consts::TAU * 0.24 * t).sin();
            tau = tracker.update_ff_tau(GimbalAimTarget { yaw, pitch: 0.0 }, dt);
        }
        assert!(
            tau <= FF_LPF_TAU_MIN + 1e-6,
            "大幅摆动时 τ 应压到下限 {FF_LPF_TAU_MIN}，实得 {tau}"
        );

        // 反过来：几乎不动的参考角必须退回慢速档，保证抗噪。
        let mut still = GimbalAimTracker::new(GimbalAimTarget { yaw: 0.0, pitch: 0.0 });
        for _ in 0..600 {
            let _ = still.update_ff_tau(GimbalAimTarget { yaw: 0.02, pitch: 0.0 }, dt);
        }
        let tau_still = still.update_ff_tau(GimbalAimTarget { yaw: 0.02, pitch: 0.0 }, dt);
        assert!(
            tau_still > 0.15,
            "参考角几乎不动时应保持大 τ 抗噪（期望 >0.15），实得 {tau_still}"
        );
    }

    /// 构造一个只有 P 项的测试配置（便于手算断言）。
    fn axis(kp: f32, max_rate: f32) -> GimbalAxisPidConfig {
        GimbalAxisPidConfig {
            kp,
            ki: 0.0,
            kd: 0.0,
            integral_limit: 1.0,
            max_rate,
            accel_lead_s: 0.0,
            // 这个测试只验证 P 项，setpoint_lead_gain 不参与 `AxisPid::step`；
            // 填默认值 1.0，保持与生产默认配置一致。
            setpoint_lead_gain: 1.0,
        }
    }

    /// 构造一个可控的单轴动力学配置：关掉摩擦/重力/滞后，便于手算断言。
    fn axis_dynamics(
        inertia: f32,
        peak_torque: f32,
        no_load_speed: f32,
        torque_gradient: f32,
    ) -> GimbalAxisDynamicsConfig {
        GimbalAxisDynamicsConfig {
            enabled: true,
            inertia,
            peak_torque,
            no_load_speed,
            torque_gradient,
            velocity_kp: 1.0,
            motor_lag: 0.0, // 关掉滞后：扭矩一步到位
            viscous_friction: 0.0,
            coulomb_friction: 0.0,
            backlash: 0.0,
            gravity_bias: 0.0,
            feedforward_gravity: false,
        }
    }

    /// 纯比例项的输出符号/大小应与误差一致。
    #[test]
    fn proportional_rate_follows_error_sign_and_magnitude() {
        let mut pid = AxisPid::default();

        assert!((pid.step(0.2, &axis(10.0, 20.0), 0.01) - 2.0).abs() < 1e-5);
        assert!((pid.step(-0.1, &axis(10.0, 20.0), 0.01) + 1.0).abs() < 1e-5);
    }

    /// 两轴必须使用各自的增益与限速（pitch 被 max_rate=1.0 截断）。
    #[test]
    fn each_axis_uses_its_own_gains_and_rate_limit() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
        });
        let yaw_config = axis(10.0, 20.0);
        let pitch_config = axis(4.0, 1.0);

        let yaw_rate = tracker.yaw.step(0.5, &yaw_config, 0.01);
        let pitch_rate = tracker.pitch.step(0.5, &pitch_config, 0.01);

        assert!((yaw_rate - 5.0).abs() < 1e-5);
        assert_eq!(pitch_rate, 1.0);
    }

    /// yaw 与 pitch 的 PID 状态互不传染。
    #[test]
    fn axis_loop_state_is_not_shared_between_yaw_and_pitch() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
        });
        let config = axis(0.0, 20.0);

        tracker.yaw.step(1.0, &config, 0.5);

        assert_eq!(tracker.yaw.integral, 0.5);
        assert_eq!(tracker.pitch.integral, 0.0);
        assert_eq!(tracker.pitch.previous_error, 0.0);
    }

    /// 积分项必须被限幅，长时间大误差也不会无限增长（anti-windup）。
    #[test]
    fn integral_term_is_bounded_against_windup() {
        let mut config = axis(0.0, 20.0);
        config.ki = 1.0;
        let mut pid = AxisPid::default();

        for _ in 0..1000 {
            pid.step(1.0, &config, 0.01);
        }

        assert_eq!(pid.integral, config.integral_limit);
    }

    /// retarget 只换设定值、保留环状态，保证命令流是连续的。
    #[test]
    fn retarget_keeps_loop_state_so_command_stream_is_continuous() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
        });
        tracker.yaw.step(0.1, &axis(10.0, 20.0), 0.01);
        let integral = tracker.yaw.integral;

        tracker.retarget(GimbalAimTarget {
            yaw: 0.5,
            pitch: 0.1,
        });

        assert_eq!(tracker.yaw.integral, integral);
        assert_eq!(tracker.target().yaw, 0.5);
    }

    /// 回归：角速度必须按**指令间隔**估算，而不是帧距。
    /// 曾经用帧距(~4ms)除"指令间累积位移"，0.5 rad/s 的真实速度被算成约 9 rad/s，
    /// 前馈被打满，每条新指令都踢云台一脚——这就是稀指令下"卡卡"感的直接来源。
    #[test]
    fn rate_estimate_uses_command_interval_not_frame_dt() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
        });
        // 目标以 0.5 rad/s 匀速运动，指令间隔 71ms（约 14/s）。
        let mut yaw = 0.0;
        for _ in 0..20 {
            yaw += 0.5 * 0.071;
            tracker.retarget_with_rate(
                GimbalAimTarget {
                    yaw,
                    pitch: 0.0,
                },
                0.071,
            );
        }
        assert!(
            (tracker.target_yaw_rate - 0.5).abs() < 0.1,
            "rate should converge to the true 0.5 rad/s, got {}",
            tracker.target_yaw_rate
        );
    }

    /// 回归：静态目标 + 测量噪声（±0.04 rad，约 ±2.3°）不应产生大幅假速度和设定值跳变。
    /// 噪声若不过滤，单次差分给出 ±1 rad/s 级假速度，外推目标会被甩离真实指令。
    #[test]
    fn noisy_static_target_does_not_produce_feedforward_spikes() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 1.0,
            pitch: 0.5,
        });
        // 交替噪声是最坏情况（单次差分幅值最大）。
        let jitter = [0.04, -0.04, 0.03, -0.03, 0.04, -0.02, 0.02, -0.04];
        for (i, j) in jitter.iter().enumerate() {
            tracker.retarget_with_rate(
                GimbalAimTarget {
                    yaw: 1.0 + j,
                    pitch: 0.5,
                },
                0.071,
            );
            // 设定值必须被低通压在真实值附近，不能跟着噪声跳。
            assert!(
                (tracker.target().yaw - 1.0).abs() < 0.03,
                "step {}: filtered setpoint drifted to {}",
                i,
                tracker.target().yaw
            );
        }
        // 前馈速度必须被压在死区/EMA 之后的小残差，不允许出现 ±1 rad/s 级假速度。
        assert!(
            tracker.target_yaw_rate.abs() < 0.5,
            "static target should not get large fake feedforward, got {}",
            tracker.target_yaw_rate
        );
    }

    /// 指令停更后前馈速度必须衰减，否则视觉掉线时云台会按残留假速度匀速漂走。
    #[test]
    fn stale_rate_decays_after_commands_stop() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
        });
        for i in 0..10 {
            tracker.retarget_with_rate(
                GimbalAimTarget {
                    yaw: 0.5 + i as f32 * 0.0355,
                    pitch: 0.0,
                },
                0.071,
            );
        }
        let rate_before = tracker.target_yaw_rate;
        assert!(rate_before > 0.3, "setup should have a real rate, got {rate_before}");

        // 视觉停更 0.5s：控制环每 5ms 子步 advance 一次。
        for _ in 0..100 {
            tracker.advance(0.005);
        }
        assert!(
            tracker.target_yaw_rate < rate_before * 0.2,
            "stale rate should decay below 20%, got {} (was {rate_before})",
            tracker.target_yaw_rate
        );
    }

    /// 外推偏移必须有上限：即使角速度估计仍有残留噪声，也不能把外推目标甩飞。
    #[test]
    fn extrapolation_offset_is_clamped() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
        });
        // 灌一个被钳到上限的大速度（连续同向跳跃）。
        for _ in 0..20 {
            tracker.retarget_with_rate(
                GimbalAimTarget {
                    yaw: 1.0,
                    pitch: 0.0,
                },
                0.071,
            );
        }
        // 推进到最大外推年龄。
        for _ in 0..24 {
            tracker.advance(0.005);
        }
        let extrapolated = tracker.extrapolated_target();
        assert!(
            (extrapolated.yaw - tracker.target().yaw).abs() <= 0.10 + 1e-6,
            "extrapolation offset must be clamped, got {}",
            extrapolated.yaw - tracker.target().yaw
        );
    }

    /// 无安装偏移、无底盘旋转时，误差应直接等于本体系的角增量。
    #[test]
    fn error_points_the_same_way_as_the_local_angles_on_a_bare_gimbal() {
        let target = Quat::from_euler(EulerRot::YXZ, 0.3, -0.2, 0.0);
        let error = tracking_error(target, Quat::IDENTITY, Quat::IDENTITY, Quat::IDENTITY);

        assert!((error.x - 0.3).abs() < 1e-5);
        assert!((error.y + 0.2).abs() < 1e-5);
    }

    /// against world X once the gimbal has yawed past 90 degrees; an error read off the
    /// 中文：守住 pitch 符号——云台转过 90° 后其俯仰轴（本体系 X）与世界 X 反向，
    /// 若用世界系修正来读误差，这里会反号并把云台推离目标。
    #[test]
    fn pitch_error_keeps_its_sign_when_the_gimbal_faces_backwards() {
        let local = Quat::from_rotation_y(std::f32::consts::PI);
        let target = local * Quat::from_rotation_x(0.1);
        let error = tracking_error(target, local, local, local);

        assert!(error.x.abs() < 1e-5, "yaw leaked {}", error.x);
        assert!((error.y - 0.1).abs() < 1e-5, "pitch error was {}", error.y);
    }

    /// 在"底盘有偏航 + 炮口有安装偏移"的情形下，闭环应仍收敛到目标角。
    #[test]
    fn closed_loop_converges_through_a_mount_offset_and_chassis_yaw() {
        let chassis = Quat::from_rotation_y(2.8);
        let mount = Quat::from_euler(EulerRot::YXZ, 0.4, 0.25, 0.15);
        let goal = Quat::from_euler(EulerRot::YXZ, 0.3, -0.2, 0.0);
        let target = chassis * goal * mount;

        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
        });
        let yaw_config = axis(10.0, 20.0);
        let pitch_config = axis(6.0, 20.0);
        // 手工积分 600 步模拟闭环（dt = 1/120 s ≈ 5 s）。
        let mut local = Quat::IDENTITY;
        let dt = 1.0 / 120.0;

        for _ in 0..600 {
            let gimbal_world = chassis * local;
            let error = tracking_error(target, local, gimbal_world, gimbal_world * mount);
            let (mut yaw, mut pitch, _) = local.to_euler(EulerRot::YXZ);
            yaw += tracker.yaw.step(error.x, &yaw_config, dt) * dt;
            pitch += tracker.pitch.step(error.y, &pitch_config, dt) * dt;
            local = Quat::from_euler(EulerRot::YXZ, yaw, pitch, 0.0);
        }

        let (yaw, pitch, _) = local.to_euler(EulerRot::YXZ);
        assert!((yaw - 0.3).abs() < 1e-3, "yaw settled at {yaw}");
        assert!((pitch + 0.2).abs() < 1e-3, "pitch settled at {pitch}");
    }

    /// 角度归一化应走最短方向（360°+0.2 与 0.2 等价）。
    #[test]
    fn wrap_angle_takes_the_short_way_around() {
        assert!((wrap_angle(std::f32::consts::TAU + 0.2) - 0.2).abs() < 1e-5);
        assert!((wrap_angle(std::f32::consts::PI + 0.1) + std::f32::consts::PI - 0.1).abs() < 1e-5);
    }

    /// 扭矩饱和：角加速度不得超过 peak_torque / inertia，哪怕指令角速度大到离谱。
    /// 这是"真机跟不上"的第一层约束，旧的纯运动学模型完全没有。
    #[test]
    fn torque_saturation_caps_angular_acceleration() {
        // gradient 很小 → 转速-转矩包络宽松（ω=0 时允许 30 N·m），于是峰值扭矩 2.0 成为唯一上限。
        let cfg = axis_dynamics(0.02, 2.0, 30.0, 1.0);
        let mut state = AxisDynamicState::default();

        // 指令 1000 rad/s（荒谬地大）：速度环必然打满。
        let delta = integrate_axis_dynamics(1000.0, &mut state, &cfg, 0.0, 0.005);

        // T 被钳到 2.0 → α = 2.0/0.02 = 100 rad/s² → 单步末 ω = 0.5 rad/s → 位移 0.0025 rad。
        assert!(
            (state.torque - 2.0).abs() < 1e-4,
            "torque {} must saturate at peak",
            state.torque
        );
        assert!((state.rate - 0.5).abs() < 1e-4, "rate {} vs 0.5", state.rate);
        assert!((delta - 0.0025).abs() < 1e-6, "delta {} vs 0.0025", delta);
    }

    /// 转速-转矩包络：稳态最高转速明显低于空载转速。
    /// 旧模型里云台能一路顶到 max_rate，真机却在高速段扭矩衰减、再也加不上去——差别就在这一层。
    #[test]
    fn speed_torque_envelope_caps_the_top_speed() {
        // 默认 yaw 参数即 GM6020：空载 33.51 rad/s、梯度 16.34、带少量摩擦。
        let cfg = GimbalAxisDynamicsConfig {
            motor_lag: 0.0,
            ..GimbalAxisDynamicsConfig::default()
        };
        let mut state = AxisDynamicState::default();

        for _ in 0..3000 {
            integrate_axis_dynamics(100.0, &mut state, &cfg, 0.0, 0.005);
        }

        // 稳态解 T_env(ω) = viscous·ω + coulomb：(33.51 − ω)/16.34 = 0.02ω + 0.05 → ω ≈ 24.6。
        assert!(
            state.rate > 23.5 && state.rate < 25.5,
            "steady rate should sit on the torque envelope, got {}",
            state.rate
        );
        assert!(state.rate < cfg.no_load_speed);
    }

    /// 齿轮回差：换向瞬间电机先空转走完间隙，输出轴不动。
    #[test]
    fn backlash_absorbs_motor_motion_on_direction_reversal() {
        let cfg = GimbalAxisDynamicsConfig {
            backlash: 0.01,
            ..axis_dynamics(0.05, 10.0, 20.0, 0.1)
        };
        // 之前一直正向转，咬合侧停在 −B/2；此刻静止，等待反向。
        let mut state = AxisDynamicState {
            rate: 0.0,
            torque: 0.0,
            backlash_offset: -0.005,
        };

        // 反向第一步：电机侧已经在转（角速度变负），但输出位移必须被间隙完全吃掉。
        let delta = integrate_axis_dynamics(-10.0, &mut state, &cfg, 0.0, 0.005);
        assert!(state.rate < 0.0, "motor should have started reversing");
        assert!(
            delta.abs() < 1e-9,
            "output must not move while backlash is taken up, got {delta}"
        );
        assert!(state.backlash_offset > -0.005, "backlash should start shifting");

        // 走完整个间隙后：输出总位移 = 电机总位移 + (offset_end − offset_start) = 电机位移 + B。
        let mut state = AxisDynamicState {
            rate: 0.0,
            torque: 0.0,
            backlash_offset: -0.005,
        };
        let (mut motor_travel, mut output_travel) = (0.0, 0.0);
        for _ in 0..10 {
            let d = integrate_axis_dynamics(-10.0, &mut state, &cfg, 0.0, 0.005);
            motor_travel += state.rate * 0.005;
            output_travel += d;
        }
        assert!(
            (output_travel - (motor_travel + 0.01)).abs() < 1e-4,
            "output should lag motor by exactly one backlash, got {output_travel} vs {motor_travel}"
        );
    }

    /// 重力前馈：DM4310 的 t_ff 通道把重力偏置顶掉后，pitch 不再被重力拖着下掉。
    /// 关闭前馈时闭环必须留出 G/kp 的角速度误差硬扛重力——这就是常驻静差的来源。
    #[test]
    fn gravity_feedforward_holds_pitch_without_droop() {
        let droop = GimbalAxisDynamicsConfig {
            enabled: true,
            inertia: 0.006,
            peak_torque: 7.0,
            no_load_speed: 20.94,
            torque_gradient: 2.79,
            velocity_kp: 1.2,
            motor_lag: 0.0,
            viscous_friction: 0.05,
            coulomb_friction: 0.0,
            backlash: 0.0,
            gravity_bias: 0.44,
            feedforward_gravity: false,
        };

        // 关闭前馈：稳态 kp·(0 − ω) − viscous·ω − G = 0 → ω ≈ −0.352 rad/s，持续下掉。
        let mut state = AxisDynamicState::default();
        for _ in 0..2000 {
            integrate_axis_dynamics(0.0, &mut state, &droop, 0.0, 0.005);
        }
        assert!(
            state.rate < -0.3,
            "without feedforward the axis droops, got {}",
            state.rate
        );

        // 打开前馈（对应 MIT 指令里的 t_ff）：电机提前出一份等量扭矩，重力被抵消，下垂归零。
        let held = GimbalAxisDynamicsConfig {
            feedforward_gravity: true,
            ..droop
        };
        let mut state = AxisDynamicState::default();
        for _ in 0..2000 {
            integrate_axis_dynamics(0.0, &mut state, &held, 0.0, 0.005);
        }
        assert!(
            state.rate.abs() < 1e-3,
            "feedforward should cancel gravity, got {}",
            state.rate
        );
    }
}
