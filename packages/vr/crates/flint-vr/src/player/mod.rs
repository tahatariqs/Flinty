//! The VR package's player part: what a launcher lists ([`PACKAGE`]).

mod blit;
pub mod body;
mod device;
mod eyes;
pub mod hands;
mod module;
#[cfg(any(windows, target_os = "linux"))]
mod openxr;
pub mod runtime;
pub mod settings;
pub mod sim;
pub mod state;
pub mod stats;
mod subsystem;
#[cfg(any(windows, target_os = "linux"))]
mod vulkan;

use crate::PACKAGE_NAME;
use crate::{VR_CLIMB, VR_GRAB, VR_HAND, VR_RIG};
use flint_package::headset::HeadsetPoint;
use flint_package::{Package, Registry, SceneCtx};

pub use device::VrHeadset;
pub use state::VrState;
pub use subsystem::VrPlayer;

/// The `vr` package (`packages/vr/package.toml`).
pub static PACKAGE: VrPackage = VrPackage;

pub struct VrPackage;

impl Package for VrPackage {
    fn name(&self) -> &'static str {
        PACKAGE_NAME
    }

    fn register(&self, registry: &mut Registry) {
        registry
            .named_subsystem(subsystem::NAME, subsystem::for_scene)
            .policy(subsystem::NAME)
            .when_left_out(left_out)
            .every_scene_modules(&[&module::VR_MODULE])
            .player_args::<settings::VrArgs>()
            .insert_point(HeadsetPoint {
                package: PACKAGE_NAME,
                open: device::open,
            });
    }
}

/// What a scene for a headset hears when the project's `[packages]` leaves
/// `vr` out.
fn left_out(ctx: &SceneCtx) -> Option<String> {
    let in_use = ctx.packages?;
    let uses: Vec<&str> = [VR_RIG, VR_HAND, VR_GRAB, VR_CLIMB]
        .into_iter()
        .filter(|c| !ctx.world.entities_with_component(c).is_empty())
        .collect();
    flint_package::left_out_line(
        in_use,
        PACKAGE_NAME,
        &uses,
        "stay where they are, on the screen",
    )
}

#[cfg(test)]
mod tests;
