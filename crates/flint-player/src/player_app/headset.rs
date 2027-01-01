//! The run's headset (ADR 0148), where a package brings one
//! ([`flint_package::headset`]): opened before the window's device, given
//! each frame's beginning and end, and drawn before the window. A run
//! without one holds an empty `Option`, and every call here is that test.

use super::PlayerApp;
use anyhow::{Context, Result};
use flint_package::headset::{
    HeadsetAsk, HeadsetDraw, HeadsetFrame, HeadsetGpu, HeadsetPoint, HeadsetWindow,
};
use flint_render::{GpuParts, RenderContext};

/// The run's headset, and whether a frame of it is open.
#[derive(Default)]
pub(crate) struct HeadsetSlot {
    device: Option<Box<dyn flint_package::Headset>>,
    /// Begun and not ended yet
    in_frame: bool,
    /// The fixed step the scene had, before the headset's
    fixed: Option<f64>,
}

impl HeadsetSlot {
    pub(crate) fn on(&self) -> bool {
        self.device.is_some()
    }

    /// The headset, for a test.
    #[cfg(test)]
    pub(crate) fn device(&self) -> Option<&dyn flint_package::Headset> {
        self.device.as_deref()
    }
}

fn gpu_of(context: &RenderContext) -> HeadsetGpu<'_> {
    HeadsetGpu {
        device: &context.device,
        queue: &context.queue,
        format: context.view_format,
    }
}

/// Physics' step under a refresh this long: the whole of it, or the share
/// that keeps 60 a second where the headset shows fewer (a runtime that
/// shows each frame twice).
fn step_of(period: f64) -> f64 {
    period / (period * 60.0 - 1e-3).ceil().max(1.0)
}

impl PlayerApp {
    /// Ask the packages for a headset, and it for the GPU it opens. Only a
    /// package the scene's project has on is asked.
    pub(super) fn open_headset(&mut self) -> Result<Option<GpuParts>> {
        let Some(point) = crate::packages::registry().point::<HeadsetPoint>() else {
            return Ok(None);
        };
        let held = self.schema_dirs.packages.as_ref();
        if held.is_some_and(|in_use| !in_use.is_on(point.package)) {
            return Ok(None);
        }
        let title = match self.core.project.root.file_name() {
            Some(name) => name.to_string_lossy().into_owned(),
            None => "Flint".to_string(),
        };
        let Some(mut headset) = (point.open)(&mut HeadsetAsk {
            resources: &mut self.core.resources,
            scene: std::path::Path::new(&self.core.scene_path),
            tables: &self.scene.tables,
            title: &title,
        })?
        else {
            return Ok(None);
        };
        let parts = headset.gpu().context("the headset's GPU")?;
        self.headset.device = Some(headset);
        Ok(parts)
    }

    /// The device and the renderer are there: the headset may make its own
    /// pictures.
    pub(super) fn start_headset(&mut self) -> Result<()> {
        let Some(headset) = self.headset.device.as_mut() else {
            return Ok(());
        };
        if let Some(context) = &self.render_context {
            return headset.start(gpu_of(context));
        }
        if let (Some(gpu), Some(renderer)) = (self.offscreen, &self.scene_renderer) {
            return headset.start(HeadsetGpu {
                device: &gpu.device,
                queue: &gpu.queue,
                format: renderer.surface_format(),
            });
        }
        Ok(())
    }

    /// The frame's first act: wait for the headset's turn, then its poses
    /// and controllers, before the clock measures the frame.
    pub(super) fn begin_headset_frame(&mut self) {
        let Some(headset) = self.headset.device.as_mut() else {
            return;
        };
        flint_core::scope!("headset_wait");
        // A frame the last draw never ended (its surface was lost)
        if std::mem::take(&mut self.headset.in_frame) {
            if let Some(context) = &self.render_context {
                headset.end_frame(gpu_of(context), &mut self.core.resources);
            }
        }
        headset.begin_frame(&mut HeadsetFrame {
            input: &mut self.input,
            resources: &mut self.core.resources,
            time: self.core.clock.total_time,
            frame_step: self.core.clock.frame_step,
            quit: &mut self.outcome.exit_requested,
        });
        self.headset.in_frame = true;
        // The headset's refresh paces the game while it shows it, and its
        // frames are whole steps: a hand held by physics is then never a
        // step behind the hand that holds it
        let period = headset.refresh_period();
        let clock = &mut self.core.clock;
        match (period, self.headset.fixed) {
            (Some(period), _) if clock.vsync_period() != Some(period) => {
                self.headset.fixed.get_or_insert(clock.fixed_timestep);
                clock.set_vsync_period(Some(period));
                clock.fixed_timestep = step_of(period);
                tracing::info!(
                    target: "player",
                    "headset pacing: {:.1} Hz, physics with it",
                    1.0 / period
                );
            }
            (None, Some(fixed)) => {
                self.headset.fixed = None;
                clock.fixed_timestep = fixed;
                clock.set_vsync_period(None);
            }
            _ => {}
        }
    }

    /// The camera is the head, once the stages have placed the play space.
    pub(super) fn place_headset_camera(&mut self) {
        if let Some(headset) = self.headset.device.as_mut() {
            headset.place_camera(&mut self.camera, &mut self.core.resources);
        }
    }

    /// Both eyes, each its own submission, before the window's image is
    /// waited for.
    pub(super) fn draw_headset(&mut self) {
        let Some(headset) = self.headset.device.as_mut() else {
            return;
        };
        flint_core::scope!("headset_draw");
        let Some(renderer) = self.scene_renderer.as_mut() else {
            return;
        };
        let format = renderer.surface_format();
        let (device, queue) = match (&self.render_context, self.offscreen) {
            (Some(c), _) => (&c.device, &c.queue),
            (None, Some(g)) => (&g.device, &g.queue),
            (None, None) => return,
        };
        headset.draw(&mut HeadsetDraw {
            gpu: HeadsetGpu {
                device,
                queue,
                format,
            },
            renderer,
            camera: &self.camera,
            world: &self.core.world,
            resources: &mut self.core.resources,
        });
    }

    /// The frame, submitted or given up, handed to the headset.
    pub(super) fn end_headset_frame(&mut self) {
        if !std::mem::take(&mut self.headset.in_frame) {
            return;
        }
        let (Some(headset), Some(renderer)) =
            (self.headset.device.as_mut(), self.scene_renderer.as_ref())
        else {
            return;
        };
        flint_core::scope!("headset_end");
        let (device, queue) = match (&self.render_context, self.offscreen) {
            (Some(c), _) => (&c.device, &c.queue),
            (None, Some(g)) => (&g.device, &g.queue),
            (None, None) => return,
        };
        let gpu = HeadsetGpu {
            device,
            queue,
            format: renderer.surface_format(),
        };
        headset.end_frame(gpu, &mut self.core.resources);
    }

    /// What the headset's run came to, for the exit report.
    pub(super) fn headset_report(&self) -> Vec<String> {
        let mut report = flint_package::ExitReport::default();
        if let Some(headset) = &self.headset.device {
            headset.exit_report(&self.core.resources, &mut report);
        }
        report.lines
    }

    /// The run is over: the headset goes before the device it draws with.
    pub(super) fn finish_headset(&mut self) {
        self.headset.in_frame = false;
        if let Some(mut headset) = self.headset.device.take() {
            headset.finish();
        }
    }
}

/// Lend the window to the headset, where there is one: true when it has
/// shown its own picture there.
pub(super) fn window_shown(
    slot: &mut HeadsetSlot,
    gpu: HeadsetGpu,
    encoder: &mut wgpu::CommandEncoder,
    view: &wgpu::TextureView,
    size: (u32, u32),
) -> bool {
    let Some(headset) = slot.device.as_mut() else {
        return false;
    };
    headset.window(&mut HeadsetWindow {
        gpu,
        encoder,
        view,
        size,
    })
}

/// Where the HUD is drawn: the headset's own picture, else `None`.
pub(super) fn hud_target(
    slot: &mut HeadsetSlot,
    gpu: HeadsetGpu,
    encoder: &mut wgpu::CommandEncoder,
    size: (u32, u32),
    format: wgpu::TextureFormat,
) -> Option<wgpu::TextureView> {
    slot.device.as_mut()?.hud_target(gpu, encoder, size, format)
}

/// The HUD is drawn in the headset's picture: over the window too.
pub(super) fn hud_drawn(
    slot: &mut HeadsetSlot,
    encoder: &mut wgpu::CommandEncoder,
    window: &wgpu::TextureView,
) {
    if let Some(headset) = slot.device.as_mut() {
        headset.hud_drawn(encoder, window);
    }
}

#[cfg(test)]
mod tests {
    use super::step_of;

    #[test]
    fn a_headsets_frame_is_whole_steps_and_never_fewer_than_sixty_a_second() {
        for (hertz, steps) in [
            (144, 1),
            (90, 1),
            (72, 1),
            (60, 1),
            (45, 2),
            (36, 2),
            (20, 3),
        ] {
            let period = 1.0 / hertz as f64;
            let step = step_of(period);
            assert!((period / step - steps as f64).abs() < 1e-9, "{hertz} Hz");
            assert!(step < 1.0 / 59.0);
        }
    }
}
