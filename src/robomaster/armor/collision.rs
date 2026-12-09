//! 装甲命中判定：子弹打中敌方装甲时给命中率统计 +1。
//! 新手导览——本文件演示的两个 Bevy 核心概念：
//! 1. **观察者（Observer）**：不是每帧执行的"系统"，而是"事件发生时被调用"的回调。
//!    普通系统适合"每帧都要做的事"，观察者适合"发生了才要做的事"（如碰撞、销毁）。
//!    avian3d 物理引擎在两个碰撞体开始接触时会发出 `CollisionStart` 事件，
//!    `add_observer` 注册的函数就被自动调用，事件内容通过第一个参数 `On<...>` 传入。
//! 2. **系统参数注入**：观察者函数的其余参数（`ResMut`、`Query`...）由引擎按类型
//!    自动提供，顺序无关——写函数时只管"声明我需要什么"。
//! 【修改】修复统计失真（原实现三个问题）：
//! 1. 监听 `CollisionEnd`（分离才计数）→ 改为 `CollisionStart`，接触瞬间计数；
//!    原方案下子弹贴住装甲不分离则永远漏计，且计数滞后。
//! 2. 原用 `remove::<CollisionEventsEnabled>()` 防重复，但 `Commands` 延迟刷新，
//!    同一物理步内接触多块装甲会重复计数 → 改为 `ProjectileStatistics.counted`
//!    集合去重（资源直写立即生效），并注册 `On<Remove, Projectile>` 观察者在
//!    子弹销毁时清理记录。
//! 3. 原不区分敌我 → 现在只统计击中**敌方**装甲（与本机 Controlled 战车比较阵营）。

use avian3d::prelude::{CollisionStart, LinearVelocity};
use bevy::prelude::{
    ChildOf, Entity, GlobalTransform, On, Plugin, Query, ResMut, Vec3, With, info,
};

use super::construct::Armor;
use crate::components::{Controlled, Infantry};
use crate::robomaster::power_rune::prelude::Projectile;
use crate::statistic::ProjectileStatistics;

/// 每当物理引擎检测到"两个碰撞体开始接触"时被调用。
/// 参数由引擎注入：`event` 是碰撞事件（含碰撞双方），`Query` 用过滤器筛出我们关心的实体。
fn handle_armor_collision(
    /*Avian3D 物理库的碰撞开始事件。事件里面存：
    - `body1, body2`：两个刚体实体
    - `collider1, collider2`：两个碰撞体实体
    > 重点区分：`body`= 刚体；`collider`= 碰撞几何体。刚体和碰撞体不一定是同一个 Entity，碰撞体经常是模型子实体。 */
    event: On<CollisionStart>,
    // `ResMut` = 可读写访问的全局资源（Res 是只读版）。
    mut stats: ResMut<ProjectileStatistics>,
    // 筛出"挂有 Projectile 组件"的实体，并顺带读它的线速度（正反面判据要用）。
    projectiles: Query<&LinearVelocity, With<Projectile>>,
    // 筛出所有装甲实体（要读它的 team 字段判断敌我）。
    armors: Query<&Armor>,
    // `ChildOf` = "父实体"关系组件；用于沿父子链向上找（见下方 iter_ancestors）。
    child_of: Query<&ChildOf>,
    // 本机玩家操控的战车（Controlled 组件全局唯一），用于比较阵营。
    my_vehicle: Query<&Infantry, With<Controlled>>,
    // 任意实体的世界变换：拿板体与车体的位置算"板面朝外"的法向。
    transforms: Query<&GlobalTransform>,
    // 所有车体的世界变换（用 Infantry 标记筛出），沿父链找到装甲所属的那台车。
    vehicle_bodies: Query<&GlobalTransform, With<Infantry>>,
) {
    /*`event.body1`：`Option<Entity>`（Avian 事件里，刚体有可能为空，所以包一层 Option）
    `projectiles.get(body)`：`Result<Entity, QueryError>`
    `.ok()`：把`Result<T,E>` → `Option<T>`，失败就变成`None`
    `.and_then(闭包)`：**Option 的链式方法**
    > 规则：
    > - 如果 `self` 是 `Some(v)` → 运行闭包，**闭包必须返回 Option**，最终结果就是闭包返回的 Option
    > - 如果 `self` 是 `None` → 不跑闭包，直接返回 `None`
    举 4 种碰撞场景
    场景 1：body1 是子弹，body2 是装甲刚体
    - `projectile_body1 = Some(子弹)`
    - `projectile_body2 = None`
    场景 2：body2 是子弹，body1 是装甲刚体
    - `projectile_body1 = None`
    - `projectile_body2 = Some(子弹)`
    场景 3：两个都不是子弹（装甲撞墙）
    - 两个变量都是`None`
    场景 4：两个都是子弹（子弹和子弹相撞） */
    let projectile_body1 = event.body1.and_then(|b| projectiles.get(b).ok().map(|v| (b, v)));
    let projectile_body2 = event.body2.and_then(|b| projectiles.get(b).ok().map(|v| (b, v)));

    // 解构 Option，两边都取不到子弹就退出。
    let Some((projectile_entity, projectile_vel)) = projectile_body1.or(projectile_body2) else {
        return;
    };

    // 子弹是 body1 时对方就是 collider2，反之亦然——算出"被打中的那方"。
    let other_collider = if projectile_body1.is_some() {
        event.collider2     // 子弹是 body1 时对方就是 collider2
        // 反之亦然
    } else {
        event.collider1
    };

    // 命中的是板体本身，或是挂在它下面的子部件。
    // 【修改】这里要拿到**实体 ID**而不只是组件：正反面判据需要用它的世界坐标算法向。
    let armor_entity = if armors.contains(other_collider) {
        Some(other_collider)
    } else {
        child_of
            .iter_ancestors(other_collider)
            .find(|ancestor| armors.contains(*ancestor))
    };
    let Some(armor_entity) = armor_entity else {
        return;
    };
    let Ok(armor) = armors.get(armor_entity) else {
        return;
    };

    // 只统计敌方装甲：与本机 Controlled 战车（全局唯一）比较阵营。
    // `.single()`：Query 的"恰好一个"取值——0 个或多个都会返回 Err；
    // 没有玩家战车在场上时（如纯观战）就不做统计。
    let Ok(mine) = my_vehicle.single() else {
        return;
    };
    if armor.team == mine.team {
        return;
    }

    // 【修改】只有打在贴纸那一面（板面外侧）才算命中；
    // 板子背面、四个侧棱、以及从车体内侧往外打的情况都不计。
    if !hits_sticker_side(
        armor_entity,
        projectile_entity,
        projectile_vel,
        &transforms,
        &child_of,
        &vehicle_bodies,
    ) {
        return;
    }

    // 资源直写立即生效：同一物理步内命中多块装甲也只计一次。
    // （这就是不用 Commands 的原因：Commands 插入的资源/组件要到下一次
    //  apply 阶段才可见，本帧内的后续观察者看不到，防重复合数会失效。）
    // mark_hit()：标记子弹命中了敌方装甲。
    stats.mark_hit(projectile_entity);
}

/// 【修改】判断这一发是不是打在**贴纸所在的那一面**（板面外侧）。
/// 判据：取"板体世界位置 − 车体中心世界位置"作为板面朝外的法向。装甲板总是装在车体四周、
/// 板面朝外，所以这个方向天然就是外法向，不必依赖各模型各自的局部轴约定。
/// 弹丸迎面飞来撞贴纸面时，它的速度方向与该法向**相反**，点乘为负；
/// 若是从背面或车体内侧打来（典型场景：弹丸打飞落地后弹起来从底下蹭到板子），
/// 点乘为正 —— 那种不算命中。
fn hits_sticker_side(
    armor_entity: Entity,
    projectile_entity: Entity,
    projectile_vel: &LinearVelocity,
    transforms: &Query<&GlobalTransform>,
    child_of: &Query<&ChildOf>,
    vehicle_bodies: &Query<&GlobalTransform, With<Infantry>>,
) -> bool {
    // 板体的世界位置。拿不到就退化成"算命中"，避免整块装甲失效。
    let Ok(armor_transform) = transforms.get(armor_entity) else {
        return true;
    };
    let armor_pos = armor_transform.translation();
    // 沿父链找到这台装甲所属的车体（挂 Infantry 的祖先），取它的世界位置。
    let outward = child_of
        .iter_ancestors(armor_entity)
        .find_map(|ancestor| vehicle_bodies.get(ancestor).ok())
        .map(|body| (armor_transform.translation() - body.translation()).normalize_or_zero());

    // 找不到车体（如前哨站这类非 Infantry 载体）时同样退化成"算命中"。
    let Some(outward) = outward else {
        return true;
    };
    if outward == Vec3::ZERO {
        return true;
    }

    // 判据 1：弹丸速度迎面撞上来（速度方向与外法向相反，点乘为负）。
    let vel = projectile_vel.0.normalize_or_zero();
    let front_by_velocity = vel.dot(outward) < 0.0;

    // 判据 2：接触瞬间弹丸位于板体的**外侧**。
    // 为什么还要这一条：`CollisionStart` 到达观察者时，弹丸速度有可能已被碰撞响应改写
    // （变成反弹后的方向），此时判据 1 会把正面命中误判成"从背面打来"。
    // 位置不受速度改写影响，两者取"或"可确保正面命中不会被筛掉。
    let front_by_position = transforms
        .get(projectile_entity)
        .map(|t| (t.translation() - armor_pos).dot(outward) > 0.0)
        .unwrap_or(false);

    let is_front = front_by_velocity || front_by_position;

    // 两条都不满足才算"背面/擦边"，此时记一条日志便于核对是否误杀（频率很低）。
    if !is_front {
        info!(
            "[DIAG] 判定为非正面: 速度·法向={:.3}, 弹丸在外侧={}, 法向={:?}",
            vel.dot(outward),
            front_by_position,
            outward
        );
    }

    is_front
}

/// 子弹销毁时清理去重记录，防止集合无限增长。
/// `On<Remove, Projectile>`：Bevy 内置的"组件/实体被移除"事件——子弹 despawn 时
/// 触发；`event.entity` 是刚销毁的实体 ID（字段，不是方法）。
fn on_projectile_removed(
    event: On<bevy::prelude::Remove, Projectile>,
    mut stats: ResMut<ProjectileStatistics>,
) {
    stats.forget(event.entity);
}

// `pub(super)`：可见性限定——只对父模块（armor/）可见，比 pub 更收紧。
// `#[derive(Default)]`：自动实现"无参默认构造"，让下面的 Plugin 用 `.default()` 创建。
#[derive(Default)]
pub(super) struct ArmorCollisionPlugin;

// `impl Plugin for ...`：实现 Bevy 的插件 trait。插件在 main.rs 的 add_plugins
// 里被安装时，build() 执行一次——这里是本文件两个观察者的注册入口。
impl Plugin for ArmorCollisionPlugin {
    fn build(&self, app: &mut bevy::app::App) {
        // 注册两个观察者：物理碰撞事件和子弹销毁事件。发生时分别触发。
        // 物理碰撞事件：当子弹与装甲碰撞时触发，统计命中敌方装甲。
        // 子弹销毁事件：当子弹 despawn 时触发，清理去重记录，防止集合无限增长。
        // 这两个事件分别触发 `handle_armor_collision` 和 `on_projectile_removed` 函数。
        // 观察者在物理系统（PhysicsSystem）和更新系统（UpdateSystem）里执行，确保在物理更新后和更新前。
        app.add_observer(handle_armor_collision);// 物理碰撞事件：统计命中敌方装甲。
        app.add_observer(on_projectile_removed);// 子弹销毁事件：清理去重记录，防止集合无限增长。
    }
}
