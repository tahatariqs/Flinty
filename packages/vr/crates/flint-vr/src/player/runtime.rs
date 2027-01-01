//! What a headset is to the package: where the head and hands are, and
//! pictures to draw the eyes into. Two are behind it: OpenXR's
//! ([`super::openxr`]) and a simulated one ([`super::sim`]), so everything
//! above it (the eyes, the window, the HUD, recentring, the rig and the
//! hands) is the same code in a test as on a head.

use super::state::{Buzz, HandState, Lens, Pose, Tracked};
use anyhow::Result;
use flint_package::headset::HeadsetGpu;
use flint_render::GpuParts;

/// Where everything is, in the runtime's own room: its floor at 0.
#[derive(Debug, Clone, Default)]
pub struct Room {
    pub head: Tracked,
    /// Each eye in the room, and what it sees
    pub eyes: Option<[Lens; 2]>,
    pub hands: [HandState; 2],
}

/// What a frame begins with.
#[derive(Debug, Clone, Copy, Default)]
pub struct Turn {
    /// The eyes are to be drawn
    pub shown: bool,
    pub focused: bool,
    /// Seconds between refreshes, while the headset paces the run
    pub period: Option<f64>,
    /// Seconds from the last frame's turn on the display to this one's, 0
    /// for the first
    pub since: f64,
    /// The player moved the room's middle from the headset's own menu
    pub recentered: bool,
    pub quit: bool,
}

/// The pictures the headset shows.
pub struct Screen {
    /// Each eye's, in pixels
    pub size: (u32, u32),
    pub format: wgpu::TextureFormat,
    /// The ones it takes in turn: an eye each
    pub pictures: Vec<[wgpu::TextureView; 2]>,
}

/// Where the HUD's panel is in the room, and its size in metres.
#[derive(Debug, Clone, Copy)]
pub struct Panel {
    pub pose: Pose,
    pub size: [f32; 2],
}

pub trait Runtime {
    /// What a person calls it
    fn name(&self) -> String;
    /// The GPU it opens, if it does.
    fn gpu(&mut self) -> Result<Option<GpuParts>> {
        Ok(None)
    }
    /// The device is ready: its pictures, each eye's sides `scale` of what
    /// the headset asks for.
    fn start(&mut self, gpu: HeadsetGpu, scale: f32, hertz: f32) -> Result<Screen>;
    /// Wait for the next turn, then fill in the room. `time` is the game's
    /// clock and `stepped` a run that is not live.
    fn begin(&mut self, time: f64, stepped: bool, room: &mut Room) -> Turn;
    /// Where the eyes will be, as well as can be told now: just before they
    /// are drawn.
    fn late(&mut self, room: &mut Room);
    /// Which of its pictures this frame is drawn into.
    fn picture(&mut self) -> Option<usize>;
    /// The HUD's own picture, of `size` and [`Screen::format`]; `None` when
    /// it shows no panels.
    fn hud(&mut self, gpu: HeadsetGpu, size: (u32, u32)) -> Option<&wgpu::TextureView>;
    fn buzz(&mut self, buzz: &Buzz);
    /// The frame is submitted: show it, and the HUD where it was drawn.
    fn end(&mut self, gpu: HeadsetGpu, panel: Option<Panel>);
    fn finish(&mut self) {}
    /// What a test reads of it.
    fn as_any(&self) -> &dyn std::any::Any;
}
