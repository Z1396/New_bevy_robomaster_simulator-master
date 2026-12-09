//! RoboMaster 模块的**顶层门面**：把各子系统插件打包成 `RoboMasterPlugins`。
//! `main.rs` 只需 `app.add_plugins(RoboMasterPlugins)` 即可全部安装。
//! 各子系统通过 `prelude` 再导出，形成"一处 import、全线可用"的体验。

use crate::robomaster::{armor, outpost, power_rune};
use bevy::app::App;
use bevy::prelude::Plugin;

// 再导出公共词汇（Team/Robot/RobotConfig 等）。
pub use crate::robomaster::common::*;
// 各子系统内部插件（非再导出，仅供下方 RoboMasterPlugins 安装）。
use crate::robomaster::outpost::prelude::OutpostPlugins;
use crate::robomaster::visibility::StatefulAppearancePlugin;
// 各子系统 prelude 的通配再导出——外部 `use robomaster::prelude::*` 即拿到全部公开类型。
pub use armor::prelude::*;
pub use outpost::prelude::*;
pub use power_rune::prelude::*;

/// robomaster 的总插件：安装后，装甲、能量机关、前哨站等系统全部就位。
/// `Default` 让它能直接以 `RoboMasterPlugins` 形式传给 `add_plugins`。
#[derive(Default)]
pub struct RoboMasterPlugins;
impl Plugin for RoboMasterPlugins {
    fn build(&self, app: &mut App) {
        app.add_plugins(StatefulAppearancePlugin)
            .add_plugins(ArmorPlugins)
            .add_plugins(PowerRunePlugins)
            .add_plugins(OutpostPlugins);
    }
}
