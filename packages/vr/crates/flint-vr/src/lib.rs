//! The VR package (ADR 0148): a game played in a headset.
//!
//! - [`player`]: the package's player part, [`player::PACKAGE`]. The
//!   headset itself (a real one through OpenXR, which is SteamVR on a PC
//!   and on a Steam Frame, or a simulated one), both eyes drawn by the
//!   engine's own renderer, and the window beside it.
//! - [`profiles`]: every controller the package knows, and which of its
//!   buttons does what. A table with no runtime in it, so a test can hold it
//!   to the OpenXR registry's own list.
//! - A `vr_rig` in a scene is the player: a body under the head that walks,
//!   turns, teleports and climbs. A `vr_hand` is a hand with a body of its
//!   own, which Box3D moves: it stops at a wall, pushes what it touches, and
//!   holds what it closes on.
//!
//! A scene with neither still shows in the headset: the head then moves
//! about wherever the scene's own camera is, so a cockpit or a chase view
//! needs nothing.
//!
//! Nothing here runs unless a run asks for a headset (`--vr on`, or `[vr]
//! mode` in the scene): no library is looked for, no subsystem is built and
//! no frame is changed.

/// The player in the room: `schemas/components/vr_rig.toml`.
pub const VR_RIG: &str = "vr_rig";
/// One of its hands: `vr_hand.toml`.
pub const VR_HAND: &str = "vr_hand";
/// How a thing is held: `vr_grab.toml`.
pub const VR_GRAB: &str = "vr_grab";
/// What may be climbed: `vr_climb.toml`.
pub const VR_CLIMB: &str = "vr_climb";
/// The scene's table: `schemas/scene/vr.toml`.
pub const VR_TABLE: &str = "vr";

/// The package's name, as its manifest (`packages/vr/package.toml`) says it.
pub const PACKAGE_NAME: &str = "vr";

pub mod profiles;

#[cfg(feature = "player")]
pub mod player;
