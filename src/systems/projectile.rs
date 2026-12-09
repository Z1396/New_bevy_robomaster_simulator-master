//! 子弹与飞镖：发射、空气阻力、到期清理。
//! 调度阶段：`setup_projectile` 在 Startup；`projectile_launch` 在
//! PostUpdate（需在 Transform 传播之后取炮口最新位姿）；`projectile_aerodynamics`
//! 在 FixedUpdate（固定步长）。

use avian3d::prelude::*; // 引入 avian3d 组件库，用于 3D 物理模拟。
use bevy::input::gamepad::{GamepadRumbleIntensity, GamepadRumbleRequest}; // 引入游戏pad 组件，用于控制震动反馈。
use bevy::prelude::*; // 引入 bevy 组件库，用于实体、组件、系统等。
use core::{f32::consts::PI, time::Duration}; // 引入核心库，用于数学常量与时间单位。

// 引入自定义组件：
use crate::components::{
    Controlled, GameLayer, Infantry, InfantryChassis, InfantryGimbal, InfantryLaunchOffset,
    ProjectileCooldown, ProjectileLifetime, ProjectileSetting,
};
use crate::config::SimulationConfig;// 引入仿真配置资源，用于获取直径、速度等参数。
use crate::robomaster::prelude::Projectile;// 引入机器人组件，用于获取弹丸参数。
use crate::statistic::ProjectileStatistics;// 引入子弹统计组件，用于记录弹丸飞行时间。
use crate::systems::{ControllerState, request_controller_rumble};// 引入控制器状态组件，用于获取玩家输入。

/// 启动时构建子弹的共享网格/材质与飞镖资产（Startup 执行一次）。
pub fn setup_projectile(
    mut commands: Commands,// 命令组件，用于创建实体、组件等。
    config: Res<SimulationConfig>,// 仿真配置资源，用于获取直径、速度等参数。
    mut meshes: ResMut<Assets<Mesh>>,// 网格资产，用于存储子弹网格。
    mut materials: ResMut<Assets<StandardMaterial>>,// 材质资产，用于存储子弹材质。
) {
    // 子弹用球体网格：半径 = 直径 / 2（config 里直径单位米，17mm 弹丸）。
    commands.insert_resource(ProjectileSetting(
        meshes.add(Sphere::new(config.projectile.diameter / 2.0)),
        materials.add(StandardMaterial {
            base_color: Color::srgba(0.132866, 1.0, 0.132869, 0.85), // 荧光绿（RGBA 0~1）
            emissive: LinearRgba::new(0.132866, 1.0, 0.132869, 0.85), // 自发光，暗处也醒目
            emissive_exposure_weight: -1.0,
            alpha_mode: AlphaMode::Opaque,
            ..default()
        }),
    ));
}

/// 延迟出膛队列：开火触发后不立即生成弹丸，等 `projectile.launch_delay` 后再出膛。
/// 出膛时会重新读取当前枪口位姿，更接近“命令→出弹”的物理延迟。
#[derive(Resource, Default)]
pub struct ProjectileLaunchQueue(pub Vec<Timer>);

/// 生成一颗普通子弹：从炮口沿视线方向射出（立即出膛/延迟出膛共用）。
fn spawn_projectile(
    commands: &mut Commands,        // 命令组件，用于创建实体、组件等。
    config: &SimulationConfig,      // 仿真配置资源，用于获取直径、速度等参数。
    setting: &ProjectileSetting,    // 子弹网格材质设置，用于创建子弹实体。
    infantry: (&Transform, &LinearVelocity, &AngularVelocity), // 车身位姿、速度、角速度，用于计算子弹出膛速度。
    gimbal: &GlobalTransform, // 陀螺仪位姿，用于计算子弹出膛方向。
    launch_offset: &Transform, // 发射点位姿，用于计算子弹出膛方向。
    controller: Option<&ControllerState>, // 控制器状态组件，用于获取玩家输入。
    rumble_requests: &mut MessageWriter<GamepadRumbleRequest>, // 震动反馈请求组件，用于发送震动反馈。
   ) {
    // 弹道方向复用第一人称相机的旋转合成，保证“准星指哪打哪”。
    let direction = (gimbal.rotation() * launch_offset.rotation
        * Quat::from_euler(EulerRot::ZYX, 0.0, 0.0, PI / 2.0))
        .mul_vec3(Vec3::NEG_Z)
        .normalize_or_zero();
    if direction == Vec3::ZERO {
        return;
    }

    // 出膛速度 = 车身当前速度 + 视线方向 × 弹速。
    let vel = infantry.1 .0 + direction * config.projectile.speed;

    commands.spawn((
        RigidBody::Dynamic,    // 动态刚体，用于模拟子弹飞行。
        Collider::sphere(config.projectile.diameter / 2.0), // 球体碰撞器，用于检测子弹碰撞。
        Mass(config.projectile.mass), // 子弹质量，用于模拟物理效果。
        Friction::new(config.projectile.friction), // 摑擦系数，用于模拟子弹与环境的摩擦。
        Restitution::new(0.3), // 弹性系数，用于模拟子弹与环境的碰撞。
        LinearDamping(config.projectile.linear_damping), // 线性阻尼系数，用于模拟子弹飞行中的阻力。
        GameLayer::projectile_collision_layers(true), // 子弹碰撞层，用于检测子弹与其他实体的碰撞。
        Mesh3d(setting.0.clone()), // 子弹网格，用于渲染子弹。
        MeshMaterial3d(setting.1.clone()), // 子弹材质，用于渲染子弹。
        LinearVelocity(vel), // 子弹线速度，用于模拟子弹飞行速度。
        AngularVelocity(infantry.2 .0), // 子弹角速度，用于模拟物理效果。
        // 子弹初始位姿，根据车身位姿、陀螺仪位姿、发射点位姿计算。
        Transform::IDENTITY.with_translation(
            infantry.0.translation + (gimbal.rotation() * launch_offset.translation),
        ), // 子弹初始位姿，根据车身位姿、陀螺仪位姿、发射点位姿计算。
        ProjectileLifetime(Timer::from_seconds(
            config.projectile.lifetime,
            TimerMode::Once,
        )),
        Projectile,
    ));

    // 生成子弹后，发送震动反馈。
    // 震动反馈：模拟子弹出膛时的物理效果，如枪声、子弹飞行等。
    request_controller_rumble(
        controller,   // 控制器状态组件，用于获取玩家输入。
        rumble_requests, // 震动反馈请求组件，用于发送震动反馈。
        GamepadRumbleIntensity {
            strong_motor: 0.45, // 强震动强度，用于模拟枪声。
            weak_motor: 0.2, // 轻震动强度，用于模拟子弹飞行。
        },
        Duration::from_millis(80), // 震动持续时间，用于模拟子弹飞行。
    );
}

/// 本机开火：受冷却限制，从炮口沿视线方向生成一颗子弹（PostUpdate）。
pub fn projectile_launch(
    time: Res<Time>,     // 时间资源，用于获取当前时间。
       mut cooldown: ResMut<ProjectileCooldown>,     // 冷却计时器，用于限制发射频率。
    mut stats: ResMut<ProjectileStatistics>,     // 子弹统计组件，用于记录弹丸飞行时间。
    config: Res<SimulationConfig>,// 仿真配置资源，用于获取直径、速度等参数。   
    _asset_server: Res<AssetServer>,// 资产服务器，用于加载 glTF 资产。
    mut commands: Commands,// 命令组件，用于创建实体、组件等。
    // `Option<Res<...>>`：控制器资源"可能不存在"（如纯视觉被试模式）。
    controller: Option<Res<ControllerState>>,// 控制器状态组件，用于获取玩家输入。
    // `MessageWriter<T>`：向"消息管道"写入待处理消息（消息 vs 事件的差别见 controller.rs 说明）。
    mut rumble_requests: MessageWriter<GamepadRumbleRequest>,// 震动反馈请求组件，用于发送震动反馈。
    setting: Res<ProjectileSetting>,// 子弹设置组件，用于获取弹丸参数。
    // 延迟出膛队列：launch_delay>0 时先入队，由 projectile_launch_dispatch 出膛。
    mut launch_queue: ResMut<ProjectileLaunchQueue>,
    // `Single<T>`：获取单个实体的组件（如炮口、云台、发射点）。
    // `With<T>`：筛选有该组件的实体。
    // `Without<T>`：筛选没有该组件的实体。
    // `Transform`：获取实体的变换组件，用于获取位置、旋转、缩放。
    // `LinearVelocity`：获取实体的线速度组件，用于获取速度。
    // `AngularVelocity`：获取实体的角速度组件，用于获取旋转速度。
    // `GlobalTransform`：获取实体的全局变换组件，用于获取全局位置、旋转、缩放。
    // `Infantry`：筛选机器人实体。
    infantry: Single<
        (&Transform, &LinearVelocity, &AngularVelocity),
        (With<Infantry>, With<Controlled>),
    >,
    // 获取云台实体的全局变换组件，用于获取全局位置、旋转、缩放。`Without<InfantryChassis>` 把底盘/根实体排除（InfantryChassis 挂在机器人实体上，不是云台实体）。
    gimbal: Single<
        (&GlobalTransform, &InfantryGimbal),
        (With<Controlled>, Without<InfantryChassis>),
    >,
    // 获取发射点实体的变换组件，用于获取位置、旋转、缩放。
    launch_offset: Single<&Transform, (With<Controlled>, With<InfantryLaunchOffset>)>,
) {
    // 冷却计时器：未到时间就本帧不开火（冷却值见 config.projectile.cooldown）。
    cooldown.tick(time.delta());
    if !cooldown.is_finished() {
        return;
    }
    cooldown.reset();// 重置冷却计时器，准备下一次开火。

    // 配置了发射延迟：只记录“已触发”，真正出膛在 dispatch 中进行。
    if config.projectile.launch_delay > 0.0 {
        launch_queue.0.push(Timer::from_seconds(
            config.projectile.launch_delay,
            TimerMode::Once,
        ));
        return;
    }

    // 无延迟：立即出膛。
    stats.increase_launch();
    spawn_projectile(
        &mut commands,
        &config,
        &setting,
        infantry.into_inner(),
        gimbal.0,
        launch_offset.into_inner(),
        controller.as_deref(),
        &mut rumble_requests,
    );
}

/// 延迟出膛调度：到点后重新读取当前枪口位姿并生成弹丸（FixedUpdate）。
pub fn projectile_launch_dispatch(
    time: Res<Time>,     // 时间资源，用于获取当前时间。                                        
    config: Res<SimulationConfig>,// 仿真配置资源，用于获取直径、速度等参数。   
    mut launch_queue: ResMut<ProjectileLaunchQueue>,// 延迟出膛队列，用于存储 launch_delay>0 的弹丸。
    mut stats: ResMut<ProjectileStatistics>,// 子弹统计组件，用于记录弹丸飞行时间。
    mut commands: Commands,// 命令组件，用于创建实体、组件等。
    controller: Option<Res<ControllerState>>,// 控制器状态组件，用于获取玩家输入。
    mut rumble_requests: MessageWriter<GamepadRumbleRequest>,// 震动反馈请求组件，用于发送震动反馈。
    setting: Res<ProjectileSetting>,// 子弹设置组件，用于获取弹丸参数。
    infantry: Single<
        (&Transform, &LinearVelocity, &AngularVelocity),     // 机器人实体的变换组件，用于获取位置、旋转、缩放。
        // `LinearVelocity`：获取实体的线速度组件，用于获取速度。
        // `AngularVelocity`：获取实体的角速度组件，用于获取旋转速度。
        (With<Infantry>, With<Controlled>),
    >,
    gimbal: Single<
        (&GlobalTransform, &InfantryGimbal),     // 云台实体的全局变换组件，用于获取全局位置、旋转、缩放。
        
        (With<Controlled>, Without<InfantryChassis>),// `InfantryGimbal`：筛选云台实体。与 controlled组件配合使用，确保云台实体被控制。
    >,
    launch_offset: Single<&Transform, (With<Controlled>, With<InfantryLaunchOffset>)>,
) {
    // 没有弹丸需要出膛，直接返回。
    if launch_queue.0.is_empty() {
        return;
    }

    // 先把查询结果取成本地引用，避免在循环里移动 `Single`。
    let infantry = infantry.into_inner();
    let gimbal = gimbal.0;
    let launch_offset = launch_offset.into_inner();

    // 到点的定时器本帧出膛；未到点的留到下一帧。
    let mut remaining: Vec<Timer> = Vec::with_capacity(launch_queue.0.len());
    // 遍历延迟出膛队列，更新定时器。
    for mut timer in launch_queue.0.drain(..) {
        // 更新定时器。
        timer.tick(time.delta());
        // 如果定时器到点，生成弹丸。
        if timer.is_finished() {
            // increase_launch：增加出膛次数统计。
            stats.increase_launch();
            // 生成弹丸。
            spawn_projectile(
                &mut commands,
                &config,                // 仿真配置组件，用于获取弹丸参数。
                &setting,                // 子弹设置组件，用于获取弹丸参数。
                infantry,                // 机器人实体的变换组件，用于获取位置、旋转、缩放。
                gimbal,                // 云台实体的全局变换组件，用于获取全局位置、旋转、缩放。
                launch_offset,                // 发射点实体的变换组件，用于获取位置、旋转、缩放。
                controller.as_deref(),                // 控制器状态组件，用于获取玩家输入。
                &mut rumble_requests,                // 震动反馈请求组件，用于发送震动反馈。
            );
        } else {
            // 未到点，留到下一帧。
            // `remaining`：存储所有未到点的定时器，用于下一次更新。
            remaining.push(timer);
        }
    }
    launch_queue.0 = remaining; // 更新延迟出膛队列，保留未到点的定时器。
}

/// 空气阻力（FixedUpdate）：按 v² 的阻力公式施力，让弹道逐渐下坠。
pub fn projectile_aerodynamics(
    config: Res<SimulationConfig>, // 模拟配置组件，用于获取弹丸参数。
    mut projectiles: Query<Forces, With<Projectile>>,
) {
    // 获取空气阻力参数。
    let aero = &config.projectile.aerodynamics;
    // 空气阻力未启用，直接返回。
    // `return`：不执行后续代码，直接退出函数。
    if !aero.enabled {
        return;
    }
    // 获取子弹直径。
    let diameter = config.projectile.diameter;
    if diameter <= 0.0 {
        return;
    }
    // 各参数取下限 0，避免配置异常导致阻力符号翻转（负阻力会变成加速）。
    let air_density = aero.air_density.max(0.0);// 空气密度，单位 kg/m³。
    let drag_coefficient = aero.drag_coefficient.max(0.0);// 阻力系数，单位无。
    if air_density == 0.0 || drag_coefficient == 0.0 {
        return;
    }

    // 迎风面积 = π r²（球体投影面积）；`k = 0.5 · ρ · Cd · A`。
    let area = PI * (diameter * 0.5).powi(2);// 投影面积，单位 m²。
    let wind = Vec3::new(aero.wind[0], aero.wind[1], aero.wind[2]);// 风速，单位 m/s。
    let k = 0.5 * air_density * drag_coefficient * area;// 阻力常量 k，单位 kg/m。

    // 遍历所有子弹实体。
    for mut forces in projectiles.iter_mut() {
        // 相对风速 = 子弹速度 - 风速；阻力 F = -k·|v|·v（方向与相对速度相反）。
        let v_rel = forces.linear_velocity() - wind;// 相对风速，单位 m/s。
        let speed = v_rel.length();// 相对速度，单位 m/s。
        if speed <= 1e-3 {
            continue; // 近静止时无需施加阻力，也避免对零向量做无意义的运算
        }
        // 施加阻力力。
        // `apply_force`：将力应用到刚体上，单位 kg·m/s²。
        forces.apply_force(-k * speed * v_rel);
    }
}

/// 帧末清理：巡检所有子弹/飞镖的寿命计时器，到期的 despawn（Cleanup 阶段）。
pub fn cleanup_projectiles(
    time: Res<Time>,
    mut commands: Commands,
    mut projectiles: Query<(Entity, &mut ProjectileLifetime)>,
) {
    for (entity, mut lifetime) in &mut projectiles {
        lifetime.tick(time.delta());
        if lifetime.is_finished() {
            // `despawn` 是延迟指令；实体真正销毁在下一次 apply 时，届时会触发
            // armor/collision.rs 注册的 `On<Remove, Projectile>` 观察者清理统计去重记录。
            commands.entity(entity).despawn();
        }
    }
}
