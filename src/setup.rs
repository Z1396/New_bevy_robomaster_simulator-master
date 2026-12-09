//! 装配工厂：把"加载好的 glTF 世界"变成"能开车、能对战的游戏实体"。
//! 本模块管两类工作：
//! 1. `setup`（在 main.rs 的 `Startup` 阶段执行一次）——灯光、主相机、屏幕文字等
//!    与具体场景无关的一次性初始化；
//! 2. `setup_*` 系列（由 scene.rs 用 `AsyncWorld::run` 在加载流程中**显式**调用）——
//!    给某个刚就绪的世界找节点、打游戏标签、挂碰撞体与刚体。它们被写成普通的 Bevy
//!    一次性系统（`In<Entity>` 收输入），既能用 Query/Commands，又能被安排在流程的
//!    确定位置执行，而不是等某个回调碰巧触发。
//! 协作者：上游是 scene.rs（决定调用时机与顺序）；下游是各系统的筛选条件——本文件插入的
//! `Controlled` / `SlapperInfantry` / `InfantryGimbal` 等标记，正是 systems/ 里
//! `Query<..., With<...>>` 所依赖的契约。
//! 新手阅读顺序：先看 `setup`（最常规的初始化），再看 `setup_vehicle`（标签装配的核心，
//! 也是理解本项目"glTF 节点命名约定"的地方），其余 `setup_*` 是同一套路的小例子。

use avian3d::prelude::*;
use bevy::anti_alias::fxaa::Fxaa; // FXAA 后处理抗锯齿（非 macOS 的默认抗锯齿）
use bevy::core_pipeline::tonemapping::Tonemapping; // 色调映射模式
use bevy::prelude::*;

// 本项目自建标签组件：Controlled/SlapperInfantry/ActiveSlapper/Spinning 是操控相关标记，
// Infantry*/GameLayer/PreciousCollision 等是单位与物理相关类型（详见 components/）。
use crate::components::{
    ActiveSlapper, Controlled, GameLayer, Infantry, InfantryChassis, InfantryGimbal,
    InfantryLaunchOffset, InfantryViewOffset, MainCamera, PreciousCollision, SlapperInfantry,
    Spinning,
};
use crate::config::SimulationConfig;
use crate::robomaster::prelude::{OutpostRoot, ScanArmor, Team};
use crate::robomaster::vehicle::movement::VehicleDynamic; // 车辆加减速模型
use crate::systems::spawn_text; // 生成左下角状态栏文字（实现在 systems/debug.rs）
use crate::util::entity_query::HierarchyQuery; // 本项目自制的层级查询 SystemParam

/// 前哨站根的标记组件（供扫描/结算系统筛选）。
#[derive(Component)]
pub struct ScanOutpost;

/// 启动时的全局初始化（`Startup` 阶段只执行一次）：屏幕文字、平行光、主相机。
/// 注意：场景里的实体（地面/机器人等）不在这里生成——它们由 `ScenePlugin` 按加载顺序产出。
pub fn setup(
    // `Commands`：延迟执行的"世界修改队列"——本帧写入，稍后统一 apply 生效。
    mut commands: Commands,
    // `Res<T>`：只读访问全局资源，这里读 config.toml 解析出的仿真配置。
    config: Res<SimulationConfig>,
) {
    // 生成左下角状态栏等 2D 文字实体。
    spawn_text(&mut commands);
    // 平行光：`illuminance` 单位是勒克斯（lux），取自 config.render.illuminance；
    // 是否投影由 config.render.shadows 决定（阴影贴图开销大，见 config.toml 的【修改】说明）。
    commands.spawn((
        // 平行光：`illuminance` 单位是勒克斯（lux），取自 config.render.illuminance；
        // 是否投影由 config.render.shadows 决定（阴影贴图开销大，见 config.toml 的【修改】说明）。
        DirectionalLight {
            color: Color::srgb(0.9, 0.95, 1.0), // 略偏冷的白光（sRGB 分量 0~1）
            illuminance: config.render.illuminance, // 灯的亮度（勒克斯）
            shadow_maps_enabled: config.render.shadows, // 是否投影阴影贴图
            contact_shadows_enabled: config.render.shadows, // 是否开启接触阴影
            ..default() // 结构体更新语法：其余字段取 Default 值
        },
        // 灯放在 (0, 4, 0)，朝原点看；上方向取 (1,1,1) 得到自然的斜射方向（单位：米）。
        Transform::from_xyz(0.0, 4.0, 0.0).looking_at(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)),
    ));

    // （中译：场景资产由 ScenePlugin 按加载顺序生成，不在本函数里。）

    // `spawn` 返回 `EntityCommands`，可继续 `.insert(...)` 往这个实体追加组件。
    let mut main_camera = commands.spawn((
        // 主相机：`Camera3d` 是 3D 相机组件，`Camera` 是通用相机组件。
        Camera3d::default(),
        Camera {
            // （中译：启用 Talos/ROS2 捕获时，屏幕上看到的是离屏捕获纹理经 UI 贴回的预览画面；
            //   为避免同一场景渲染两遍，这台相机保持不激活。两个 `#[cfg]` 分支在编译期二选一。）
            #[cfg(feature = "talos")]
            is_active: false,
            #[cfg(not(feature = "talos"))]
            is_active: config.preview.enabled,
            // clear_color: ClearColorConfig::Custom(Color::BLACK),
            ..default()
        },
        // 透视投影：`fov` 需要弧度，而 config.toml 里写的是**度**，故 `to_radians()` 转换；
        // `near`/`far` 是裁剪面距离（米），far 取极大值以保证远景（天空/远山）不被裁掉。
        Projection::Perspective(PerspectiveProjection {
            fov: config.camera.fov.to_radians(), // 视野角度（弧度）
            near: 0.1, // 近裁剪面距离（米）
            far: 500000000.0, // 远裁剪面距离（米）
            ..default()
        }),
        // 关闭色调映射：输出保持线性原始色彩，便于视觉算法（Talos）拿到未经美化的图像。
        Tonemapping::None,
        // 关 MSAA：Talos 按原始像素取图，抗锯齿会改变像素语义并额外耗时。
        Msaa::Off,
        // 初始位姿：原点上方 10 m、后方 15 m 处朝原点看（`Vec3::Y` 指定世界上方为"上"）。
        Transform::from_xyz(0.0, 10.0, 15.0).looking_at(Vec3::new(0.0, 0.0, 0.0), Vec3::Y),
        // `MainCamera` 是本项目的相机标记；`follow_offset` 是跟随相机相对目标的偏移（米）。
        MainCamera {
            follow_offset: Vec3::from_array(config.camera.follow_offset),
        },
    ));
    if config.render.main_camera_fxaa {
        // FXAA：一种便宜的屏幕空间抗锯齿。
        main_camera.insert(Fxaa::default());
    }
    // 标记这台相机是"捕获源"：talos/ros2 的离屏渲染会从它取图（见 capture/ 模块）。
    #[cfg(feature = "talos")]
    main_camera.insert(crate::capture::CaptureSource);
}

/// 给 `OUTPOST.glb` 里的两座前哨站打标签。
/// `In<Entity>`：一次性系统的输入参数——调用方 `w.run(setup_outposts, outpost)` 传入的
/// `root` 就在这里。这类系统不进每帧调度，而是被显式执行一次。
pub fn setup_outposts(
    In(root): In<Entity>,
    mut commands: Commands,
    children: Query<&Children>,
    name: Query<&Name>,
) {
    // `iter_descendants`：深度优先遍历 root 的全部后代（不含 root 自身）。
    // `for_each` 与 `for` 循环等价，只是形式更紧凑。
    children.iter_descendants(root).for_each(|e| {
        // 拿不到 `Name` 组件（无名节点）就跳过——`let-else` 提前退出本次闭包调用。
        let Ok(name) = name.get(e) else {
            return;
        };
        // 按节点名匹配（OUTPOST.glb 里必须就叫这两个名字，属资产命名契约）。
        if name.as_str() == "OUTPOST_1" {
            commands.entity(e).insert(OutpostRoot::new(Team::Red));
        }
        if name.as_str() == "OUTPOST_2" {
            commands.entity(e).insert(OutpostRoot::new(Team::Blue));
        }
    })
}

/// 把一个刚加载完成的机器人世界装配成可驾驶、可对战的车辆：刚体、装甲碰撞层、底盘、云台。
/// 调用时机：由 scene.rs 在每台机器人 `spawn` 并 `await` 就绪之后调用一次。
/// 本项目约定的 glTF 节点命名契约（缺一不可，改资产时必须保持一致）：
///   `<root> → VEHICLE → BASE`（底盘）、`VEHICLE → GIMBAL`（云台）；
///   云台下还有 `SHOT_DIRECTION`（炮口/发射点）与 `CAM_DIRECTION`（相机/瞄准点）。
///   `HierarchyQuery` 正是按这些名字找节点的（见 util/entity_query.rs）。
pub fn setup_vehicle(
    In(root): In<Entity>,
    mut commands: Commands,
    // `HierarchyQuery`：本项目自制的 SystemParam，一次性提供 children（往下遍历）与
    // child_of/name（按名字筛选）三张查询表。Bevy 会像注入普通参数那样自动构造它。
    query: HierarchyQuery,
    // 读出根实体上的身份标签。除 `Infantry` 外都写成 `Option<&..>`：表示该组件"可能有、
    // 也可能没有"，随后用 `.is_some()` 转成 bool 使用。`Option` 在这里充当"可选过滤器"。
    root_query: Query<(
        Entity,
        &Infantry,
        Option<&Controlled>,
        Option<&ActiveSlapper>,
        Option<&Spinning>,
    )>,
    sim_config: Res<SimulationConfig>,
) {
    // 一次查询取回 5 个字段的元组（Rust 的解构赋值）；`expect` 声明不变量：只在 Infantry 根上调用。
    let (root, infantry, is_local, is_active, is_spinning) = root_query
        .get(root)
        .expect("setup_vehicle called on an entity that is not an Infantry root");
    // 能直接从 `&Infantry` 借用里取出字段值，说明 `Team` 与 `RobotConfig` 都实现了 Copy
    //（拷贝语义）；否则就需要 `.clone()` 或改为借引用。
    let team = infantry.team;
    let config = infantry.config;
    let is_local = is_local.is_some();
    let is_active = is_active.is_some();
    let is_spinning = is_spinning.is_some();
    // 本机玩家车：给它的**所有后代**节点都挂 `Controlled`，这样玩家操控系统、以及
    // camera/input/projectile 里的 `With/Without<Controlled>` 过滤器都能定位到它。
    if is_local {
        query.children.iter_descendants(root).for_each(|e| {
            commands.entity(e).insert(Controlled);
        });
    } else {
        query.children.iter_descendants(root).for_each(|e| {
            // 展示战车（Spinning）不是 AI，只是能被 Tab 选中：子节点不挂 SlapperInfantry；
            // 子节点的 ActiveSlapper 由 switch_slapper_control 在选中时运行时补挂。
            if !is_spinning {
                commands.entity(e).insert(SlapperInfantry);
            }
            if is_active {
                commands.entity(e).insert(ActiveSlapper);
            }
        });
    }
    // 碰撞层区分 self/other：本机车的子弹只打敌方装甲，故"自己"与"他人"用不同层（见 components/physics.rs）。
    let vehicle_body_collision_layers = GameLayer::vehicle_body_collision_layers(is_local);
    let vehicle_armor_collision_layers = GameLayer::vehicle_armor_collision_layers(is_local);

    // 根实体 = 整车刚体。参数含义与单位：
    // - `VehicleDynamic::new(max_speed m/s, linear_acceleration m/s², acceleration_exponent 无量纲)`
    // - `Collider::compound`：组合碰撞体，每项是 (相对位置 m, 旋转, 子碰撞体)，
    //   子体 `Collider::cylinder(半径 m, 高 m)`——这里是整车底部的近似圆柱；
    // - `CollisionMargin(0.005)` 0.005 m 碰撞余量；`Mass(15.0)` 15 kg；
    //   `Restitution::new(0.01)` 弹性 0.01（几乎不反弹）；`AngularDamping(50.0)` 角阻尼，抑制打转。
    commands.entity(root).insert((
        RigidBody::Dynamic, // 动态刚体，响应物理力
        // 车辆动态参数：最大速度、线性加速度、加速度指数
        VehicleDynamic::new(
            sim_config.vehicle.max_speed,
            sim_config.vehicle.linear_acceleration,
            sim_config.vehicle.acceleration_exponent,
        ),
        // 组合碰撞体：包含一个圆柱碰撞体，用于检测与环境的碰撞
        Collider::compound(vec![(
            Vec3::new(0.0, -0.115649, 0.0),  
            Quat::IDENTITY,
            Collider::cylinder(0.2593615, 0.239), 
        )]),
        CollisionMargin(0.005), // 碰撞余量，0.005 m
        vehicle_body_collision_layers, // 车身碰撞层：与环境碰撞时，只触发一次事件
        Mass(15.0),     // 车身质量，15 kg
        Restitution::new(0.01),// 弹性 0.01（几乎不反弹）
        AngularDamping(50.0), // 角阻尼，抑制打转
    ));

    // 装甲碰撞层挂到整车所有后代（装甲板是子节点）；与车身层分开，才能做到"子弹只打装甲"。
    query.children.iter_descendants(root).for_each(|e| {
        commands.entity(e).insert(vehicle_armor_collision_layers);
    });

    // HierarchyQuery 链式查询：`of(root)` 从根出发，`any()` 向下取一层全部子节点，
    // `exact("VEHICLE")` 只留名字恰好等于 "VEHICLE" 的，`flatten()` 把结果固化成可复用的迭代器。
    // 之后 `exact("BASE")` 表示"在 VEHICLE 下再下一层找 BASE"，`one()` 取"恰好一个"、
    // 找不到返回 None——这里 `unwrap()` 是在断言"资产必须符合上述节点命名契约"。
    let iter = query.of(root).any().exact("VEHICLE").flatten();
    let base = iter.clone().exact("BASE").one().unwrap();
    // 底盘节点：`InfantryChassis` 存底盘姿态（yaw/roll/pitch 与 yaw 角速度，单位弧度、弧度/秒）；
    // `ScanArmor` 携带阵营与装甲规格，供视觉/命中判定使用。
    commands.entity(base).insert((
        InfantryChassis::default(),
        ScanArmor::new(team, config.armor),
    ));
    // exact("GIMBAL") 表示"在 VEHICLE 下再下一层找 GIMBAL"，`one()` 取"恰好一个"、
    // 找不到返回 None——这里 `unwrap()` 是在断言"资产必须符合上述节点命名契约"。
    let gimbal = iter.exact("GIMBAL").one().unwrap();
    // 云台节点：随动于底盘但独立瞄准（`InfantryGimbal` 存 local_yaw/pitch，单位弧度）。
    commands.entity(gimbal).insert(InfantryGimbal::default());
    // 炮口与瞄准点只对"本机"（有相机的那台）有意义。
    if is_local {
        // flatten() 把结果固化成可复用的迭代器，`exact("SHOT_DIRECTION")` 表示"在 GIMBAL 下再下一层找 SHOT_DIRECTION"，`one()` 取"恰好一个"、
        // 找不到返回 None——这里 `unwrap()` 是在断言"资产必须符合上述节点命名契约"。
        // 所以这里 `unwrap()` 是安全的，因为 GIMBAL 下有且只有一个 SHOT_DIRECTION 节点。
        let q = query.of(gimbal).flatten();
        // SHOT_DIRECTION：子弹从此节点的位置/朝向射出（PostUpdate 的 projectile_launch 会读它）。
        commands
            .entity(q.clone().exact("SHOT_DIRECTION").one().unwrap())
            //插入InfantryLaunchOffset组件
            .insert(InfantryLaunchOffset);
        // CAM_DIRECTION：第一人称/自瞄视角所在节点——与 camera.rs 的 Robot 模式保持一致的契约。
        commands
            //.entity表示获取CAM_DIRECTION节点的实体从q（HierarchyQuery）中提取出来
            .entity(q.exact("CAM_DIRECTION").one().unwrap())
            .insert(InfantryViewOffset);
    }
}

/// （中译：map 作为参数传入而没挂成组件——它只是"加载这一瞬间的指令"，不是世界需要长期保留的状态。）
/*读取实体名字 name
    ↓
map.get(name) 精确查找
    ↓
Some → entry=value，结束
None → 进入or_else分支
    ↓
遍历map所有(k,v):
    实体name 去掉前缀k，得到rest?
        ├─ 剥离失败 → None，下一个k
        └─ 剥离成功，rest是不是以.开头？
             ├─ 是 → Some(v)，find_map停止遍历，返回v
             └─ 否 → None，继续下一个k
遍历全部key都不满足 → 返回None
 */
pub fn setup_collision(
    // `In<(Entity, PreciousCollision)>`：一次性系统的输入是一个元组（根实体 + 名称→构造表）。
    In((root, map)): In<(Entity, PreciousCollision)>,
    mut commands: Commands,
    children: Query<&Children>,
    // `Query<&Name, With<Children>>`：`With<Children>` 是过滤器——只有"有子节点"的实体
    // 才会进入本查询结果（碰撞体正是挂在这些节点上）。
    name: Query<&Name, With<Children>>,
// 【修改】返回值从 `()` 改为 `Result<Vec<Entity>, String>`，原因见函数末尾的"缺失节点检测"。
// - `Ok(roots)`：`roots` 是这次真正挂上碰撞构造器的节点，供调用方（将来可做
//   "等这些节点的碰撞体真的建好"的检查）使用；
// - `Err(msg)`：构造表里有节点名在这棵子树中**一个都没匹配上**，消息会列出来是哪几个。
) -> Result<Vec<Entity>, String> {
    // 先只做"查表"，把要处理的 (实体, 构造指令) 收集起来，暂不动世界。
    // 分成两趟（先收集、后插入）是为了在插入之前就能判断"哪些表名没被匹配到"。
    let mut targets = Vec::new();
    // 记录"构造表里被真正匹配到的键名"，用于最后反查有没有漏网的表项。
    let mut matched = bevy::platform::collections::HashSet::new();
    //iter_descendants()返回一个迭代器，每个元素是(&'a Entity)元组
    //每个元素的实体是root的后代节点
    for e in children.iter_descendants(root) {
        // 获取节点的名称也就是blender中节点的名称
        // 例如：robot:123、cam:456
        let Ok(name) = name.get(e) else {
            continue;
        };
        // 【修改】名字查表：先精确匹配；找不到再退化为"key 后紧跟一个点"的前缀匹配。
        // 原因：DCC（Blender 等）导出重名节点时会自动追加 `.001` `.002` … 后缀，例如
        // RMUC.glb 的地面被切成 GROUND_DENSE、GROUND_DENSE.001 … GROUND_DENSE.025 共 26 块。
        // 只按精确名匹配会漏掉其中 25 块，导致车从没有碰撞体的地面穿下去。
        // 注意不能用朴素的 starts_with：那样 FACE_x_TARGET_y_ACTIVE 会误配到
        // FACE_x_TARGET_y_ACTIVATED（能量机关的靶位状态名）。
        // `PreciousCollision` 对 HashMap 实现了 `Deref`，故可直接 `.get(...)`。
        // 【修改】查表结果额外带上"匹配到的键名本身"（精确匹配时是节点名，前缀匹配时是表里
        // 的 key），供下面的缺失检测使用。原代码只返回 `v`（构造指令）。
        let entry = map
            .get(name.as_str())
            .map(|v| (name.as_str().to_owned(), v))
            .or_else(|| {
                //map.iter()返回一个迭代器，每个元素是(&'a str, &'a PreciousCollision)元组
                //find_map()返回一个迭代器，每个元素是Option<&'a PreciousCollision>
                map.iter().find_map(|(k, v)| {
                    //strip_prefix()返回一个Option<&'a str>
                    //如果k是name的前缀，返回Some(rest)
                    //否则返回None
                    /*示例：
                    let s = "robot:123";
                    let k = "robot:";
                    let res = s.strip_prefix(k.as_str());
                    // s 以 robot: 开头 → Some("123")
                    let s2 = "cam:456";
                    let res2 = s2.strip_prefix(k.as_str());
                    // 不是robot:开头 → None */
                    let rest = name.as_str().strip_prefix(k.as_str())?;
                    // 如果rest以点开头，说明是前缀匹配，返回Some((k, v))
                    // 否则返回None
                    rest.starts_with('.').then_some((k.clone(), v))
                })
            });
        // `let-else` 把元组解构成"匹配到的键名 + 四个借用字段"。
        let Some((matched_key, (constructor, layer, visibility, rigid))) = entry else {
            continue;
        };
        matched.insert(matched_key);
        targets.push((e, (constructor, layer, visibility, rigid)));
    }

    // 【修改】缺失节点检测：构造表里声明了、但整棵子树一个都没匹配上的节点名。
    // 这是**静默失败的高发区**——换了地图资源（如 GROUND.glb → RMUC.glb）而节点名对不上时，
    // 旧代码什么都不报，场面表现为"车从地面掉下去"却查不到原因。这里直接把缺失的名字列出来。
    let mut missing: Vec<_> = map.keys().filter(|name| !matched.contains(*name)).collect();
    missing.sort(); // 排序只为让报错顺序稳定、便于比对
    if !missing.is_empty() {
        return Err(format!(
            "scene {root:?} is missing collision nodes: {missing:?}"
        ));
    }

    // 第二趟：真正插入组件。
    let mut roots = Vec::with_capacity(targets.len());
    for (e, (constructor, layer, visibility, rigid)) in targets {
        roots.push(e);
        // `rigid` 是 `&Option<RigidBody>`；`if let Some(rigid)` 借出内部值。
        if let Some(rigid) = rigid {
            // 插入组件需要所有权：`*rigid`/`*layer` 拷贝（`RigidBody`/`CollisionLayers` 是 Copy），
            // `constructor.clone()` 克隆构造器。
            commands
                .entity(e)
                .insert((*rigid, constructor.clone(), *layer));
        } else {
            commands.entity(e).insert((constructor.clone(), *layer));
        }
        // 只有需要隐藏的节点才显式插入 `Visibility::Hidden`（默认可见，无需重复设置）。
        if visibility == &Visibility::Hidden {
            commands.entity(e).insert(*visibility);
        }
    }
    // 一切正常：交回"这次处理过的节点"，供调用方按需检查碰撞体是否真的建成。
    Ok(roots)
}

#[cfg(test)]
mod tests {
    //! `setup_collision` 的回归测试。重点是锁住两件事：
    //! 1. 构造表里声明了却没匹配上的节点名必须报错（换地图时最常见的静默失败）；
    //! 2. `.001` / `.002` 这类导出后缀仍能匹配（RMUC.glb 的地面就是这么切块的）。
    use super::*;
    use bevy::ecs::system::RunSystemOnce;
    use std::collections::HashMap;

    /// 搭一棵 `root → 若干命名节点 → 各一个叶子` 的树。
    /// 中间层必须真的有 `Children`，因为 `setup_collision` 的查询是 `Query<&Name, With<Children>>`。
    /// `Children` 的字段是私有的，所以只能借 `add_child` 让引擎自己维护父子关系。
    fn tree(names: &[&str]) -> (World, Entity) {
        let mut world = World::new();
        let root = world.spawn_empty().id();
        for name in names {
            let node = world.spawn(Name::new(name.to_string())).id();
            world.entity_mut(root).add_child(node);
            let leaf = world.spawn_empty().id();
            world.entity_mut(node).add_child(leaf);
        }
        (world, root)
    }

    fn entry(name: &str) -> PreciousCollision {
        PreciousCollision(HashMap::from([(
            name.to_string(),
            (
                ColliderConstructorHierarchy::new(
                    ColliderConstructor::TrimeshFromMeshWithConfig(TrimeshFlags::all()),
                ),
                GameLayer::environment_collision_layers(),
                Visibility::Visible,
                Some(RigidBody::Static),
            ),
        )]))
    }

    /// `run_system_once_with` 是双层 Result：外层是"系统跑没跑起来"，
    /// 内层才是 `setup_collision` 自己返回的 `Result<Vec<Entity>, String>`。
    fn run(world: &mut World, root: Entity, map: PreciousCollision) -> Result<Vec<Entity>, String> {
        world
            .run_system_once_with(setup_collision, (root, map))
            .expect("setup_collision 应当能正常跑起来")
    }

    #[test]
    fn matched_node_is_given_a_collider_constructor() {
        let (mut world, root) = tree(&["GROUND_DENSE"]);
        let result = run(&mut world, root, entry("GROUND_DENSE"));
        assert!(result.is_ok(), "匹配到了却报错：{result:?}");
        assert_eq!(result.unwrap().len(), 1, "应当只有一个节点挂上构造器");
    }

    #[test]
    fn exported_duplicate_suffixes_still_match() {
        // RMUC.glb 把地面切成 GROUND_DENSE、GROUND_DENSE.001 … 共 26 块，
        // 构造表里只有一条 "GROUND_DENSE"，靠前缀匹配覆盖其余分块。
        let (mut world, root) = tree(&["GROUND_DENSE", "GROUND_DENSE.001", "GROUND_DENSE.002"]);
        let result = run(&mut world, root, entry("GROUND_DENSE"));
        assert!(result.is_ok(), "后缀分块应当被匹配到：{result:?}");
        assert_eq!(result.unwrap().len(), 3, "三块地面都要挂上构造器");
    }

    #[test]
    fn unmatched_table_entry_is_reported() {
        // 换地图后节点名对不上时最容易静默失败：这里必须报出缺的是哪个名字。
        let (mut world, root) = tree(&["GROUND_DENSE"]);
        let mut map = entry("GROUND_DENSE");
        let template = map.0.remove("GROUND_DENSE").unwrap();
        map.0.insert("NOT_IN_THIS_MAP".to_string(), template);
        let error = run(&mut world, root, map).unwrap_err();
        assert!(
            error.contains("NOT_IN_THIS_MAP"),
            "报错里应当点名缺失的节点，实际是：{error}"
        );
    }
}
