//! A headset the run is seen in (ADR 0148): the kernel's half of virtual
//! reality. The kernel knows that a picture may be wanted for each eye, that
//! a runtime may have to open the GPU and say when a frame begins, and that
//! the window may show what an eye saw. It knows no runtime, no controller
//! and no hand: those are the package's (`vr`) behind [`Headset`].
//!
//! A package that has one registers a [`HeadsetPoint`]. The player asks it
//! once, before its window has a device; with no point, or a point that
//! answers `None`, the run holds no headset and every frame is the one it
//! always was: each place below is one test of an `Option` that is empty.
//!
//! The frame, with a headset:
//!
//! | when | what |
//! |---|---|
//! | before the window's device | [`HeadsetPoint::open`], then [`Headset::gpu`]: the GPU the runtime opens, if it does |
//! | once the renderer is made | [`Headset::start`] |
//! | the frame's first act, before the clock ticks | [`Headset::begin_frame`]: waits for the runtime's turn, then the poses and the controllers |
//! | the camera final, before the world is read | [`Headset::place_camera`]: the camera is the head |
//! | before the window's image is acquired | [`Headset::draw`]: both eyes, each a submission |
//! | the window's frame | [`Headset::window`]: an eye's picture, or `false` for the scene drawn again |
//! | the HUD | into [`Headset::hud_target`], then [`Headset::hud_drawn`] |
//! | the frame submitted | [`Headset::end_frame`]: handed to the runtime |
//! | the run's end | [`Headset::finish`], before the device goes |

use crate::{ExitReport, Resources};
use flint_ecs::FlintWorld;
use flint_render::{Camera, GpuParts, SceneRenderer};
use flint_runtime::InputState;

/// The registration point (`Registry::insert_point`) of the package that
/// has headsets.
pub struct HeadsetPoint {
    /// Its package: one a project leaves out is never asked.
    pub package: &'static str,
    /// The headset this run is played in, or `None` when it wasn't asked
    /// for. An error ends the run: it was asked for and there is none.
    pub open: OpenHeadset,
}

/// A package's way to open one.
pub type OpenHeadset = fn(&mut HeadsetAsk) -> anyhow::Result<Option<Box<dyn Headset>>>;

/// What a run says when it asks for a headset.
pub struct HeadsetAsk<'a> {
    /// The run's, its packages' command-line flags among them.
    pub resources: &'a mut Resources,
    /// The first scene's file, and its top-level tables.
    pub scene: &'a std::path::Path,
    pub tables: &'a toml::Table,
    /// What the runtime's own screens call the game.
    pub title: &'a str,
}

/// The GPU everything is drawn with.
#[derive(Clone, Copy)]
pub struct HeadsetGpu<'a> {
    pub device: &'a wgpu::Device,
    pub queue: &'a wgpu::Queue,
    /// The format the renderer draws in.
    pub format: wgpu::TextureFormat,
}

/// What a frame's beginning is lent.
pub struct HeadsetFrame<'a> {
    pub input: &'a mut InputState,
    pub resources: &'a mut Resources,
    /// Game seconds since the run began, and the fixed seconds of a frame
    /// of a stepped run.
    pub time: f64,
    pub frame_step: Option<f64>,
    /// Set to end the run: the player left the game from the runtime's own
    /// menu.
    pub quit: &'a mut bool,
}

/// What the eyes are drawn with.
pub struct HeadsetDraw<'a> {
    pub gpu: HeadsetGpu<'a>,
    pub renderer: &'a mut SceneRenderer,
    /// The head, where [`Headset::place_camera`] put it.
    pub camera: &'a Camera,
    pub world: &'a FlintWorld,
    pub resources: &'a mut Resources,
}

/// The window's picture, while it is encoded.
pub struct HeadsetWindow<'a> {
    pub gpu: HeadsetGpu<'a>,
    pub encoder: &'a mut wgpu::CommandEncoder,
    /// The window, in the renderer's format.
    pub view: &'a wgpu::TextureView,
    pub size: (u32, u32),
}

/// A headset the run is seen in; see the module docs for the order.
pub trait Headset {
    /// The GPU its runtime opened, for the window and the renderer to draw
    /// with too; `None` leaves the player to open its own.
    fn gpu(&mut self) -> anyhow::Result<Option<GpuParts>> {
        Ok(None)
    }

    /// The device is ready.
    fn start(&mut self, gpu: HeadsetGpu) -> anyhow::Result<()>;

    /// Wait for the runtime's turn to begin a frame, then read where the
    /// head and the hands will be when it is seen.
    fn begin_frame(&mut self, frame: &mut HeadsetFrame);

    /// Seconds between the headset's refreshes while it paces the frame;
    /// `None` while it doesn't.
    fn refresh_period(&self) -> Option<f64>;

    /// Put the camera where the head is.
    fn place_camera(&mut self, camera: &mut Camera, resources: &mut Resources);

    /// Draw both eyes.
    fn draw(&mut self, draw: &mut HeadsetDraw);

    /// Show the window what the headset shows. `false` and the scene is
    /// drawn for the window again, from the head.
    fn window(&mut self, window: &mut HeadsetWindow) -> bool;

    /// Where the HUD is drawn instead of over the window, `size` pixels of
    /// `format`, cleared; `None` leaves it over the window alone.
    fn hud_target(
        &mut self,
        gpu: HeadsetGpu,
        encoder: &mut wgpu::CommandEncoder,
        size: (u32, u32),
        format: wgpu::TextureFormat,
    ) -> Option<wgpu::TextureView>;

    /// The HUD is in its target: lay it over the window too.
    fn hud_drawn(&mut self, encoder: &mut wgpu::CommandEncoder, window: &wgpu::TextureView);

    /// The frame is submitted: give it to the runtime. Called once for
    /// every [`begin_frame`](Self::begin_frame), whether or not the window
    /// was drawn.
    fn end_frame(&mut self, gpu: HeadsetGpu, resources: &mut Resources);

    /// What the run's exit report says of it.
    fn exit_report(&self, _resources: &Resources, _report: &mut ExitReport) {}

    /// The run ends: let the GPU go before its device does.
    fn finish(&mut self) {}

    /// What a test reads of it.
    fn as_any(&self) -> &dyn std::any::Any;
}
