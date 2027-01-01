//! The run's headset, as the kernel has it (`flint_package::Headset`): the
//! frame laid over a [`Runtime`]. Recentring, the eyes, the window beside
//! them, the HUD's panel, the controllers as a gamepad, and what it all
//! costs are here, once, for a real headset and a simulated one.

use super::blit::{self, Blit, Lay, Source};
use super::eyes;
use super::runtime::{Panel, Room, Runtime, Turn};
use super::settings::{Follow, Mode, Scale, Settings, Spectator, VrArgs};
use super::state::{self, standing, yaw_of, yaw_turn, Pose, Side, VrAsk, VrState};
use super::stats::{GpuClock, Steps, VrStats};
use crate::profiles::Act;
use anyhow::{Context, Result};
use flint_package::headset::{HeadsetAsk, HeadsetDraw, HeadsetFrame, HeadsetGpu, HeadsetWindow};
use flint_package::{ExitReport, Headset, Resources};
use flint_physics::engine::prelude::*;
use flint_render::{Camera, EyeShadows, EyeTarget, EyeView, GpuParts};
use web_time::Instant;

/// The package's headset for this run: what `HeadsetPoint::open` is.
pub fn open(ask: &mut HeadsetAsk) -> Result<Option<Box<dyn Headset>>> {
    let settings = Settings::read(ask.tables, ask.resources.get::<VrArgs>());
    let runtime: Box<dyn Runtime> = match settings.mode {
        Mode::Off => return Ok(None),
        Mode::Sim => {
            let track = match &settings.track {
                Some(path) => read_track(path, ask.scene)?,
                None => Default::default(),
            };
            Box::new(super::sim::Sim::new(track))
        }
        Mode::On => real(ask.title).context("no headset to play in")?,
        Mode::Auto => match real(ask.title) {
            Ok(runtime) => runtime,
            Err(e) => {
                tracing::info!(target: "player", "no headset, so on the screen: {e:#}");
                return Ok(None);
            }
        },
    };
    tracing::info!(target: "player", "in VR: {}", runtime.name());
    Ok(Some(Box::new(VrHeadset::new(
        runtime,
        settings,
        ask.resources,
    ))))
}

/// The track a scene or the command line names: beside the scene, else
/// where the run was started.
fn read_track(path: &std::path::Path, scene: &std::path::Path) -> Result<super::sim::Track> {
    use flint_core::vfs;
    let beside = scene.parent().map(|dir| dir.join(path));
    let path = match beside {
        Some(beside) if vfs::is_file(&beside) => beside,
        _ => path.to_path_buf(),
    };
    let text = vfs::read_to_string(&path)
        .with_context(|| format!("the headset's track {}", path.display()))?;
    super::sim::Track::parse(&text)
        .with_context(|| format!("the headset's track {}", path.display()))
}

#[cfg(any(windows, target_os = "linux"))]
fn real(title: &str) -> Result<Box<dyn Runtime>> {
    Ok(Box::new(super::openxr::OpenXr::open(title)?))
}

#[cfg(not(any(windows, target_os = "linux")))]
fn real(_title: &str) -> Result<Box<dyn Runtime>> {
    anyhow::bail!("headsets are played in on Windows and Linux (SteamVR) alone")
}

/// What is made once the device is.
struct Made {
    device: wgpu::Device,
    queue: wgpu::Queue,
    /// What the renderer draws in
    format: wgpu::TextureFormat,
    size: (u32, u32),
    /// The headset's own pictures, and what they are
    pictures: Vec<[Source; 2]>,
    shown_format: wgpu::TextureFormat,
    blit: Blit,
    /// The eyes drawn straight into the headset's pictures take nothing
    /// more; one of another format, or in two parts, is laid in from these
    parts: Vec<Part>,
    views: [EyeView; 2],
    clock: Option<GpuClock>,
    hud: Option<Hud>,
}

/// A part of each eye drawn apart from the headset's own picture.
struct Part {
    views: [EyeView; 2],
    sources: [Source; 2],
    size: (u32, u32),
}

struct Hud {
    source: Source,
    size: (u32, u32),
    format: wgpu::TextureFormat,
}

pub struct VrHeadset {
    runtime: Box<dyn Runtime>,
    settings: Settings,
    made: Option<Made>,
    room: Room,
    /// The room's middle and front, where the player last said so
    centre: Option<Pose>,
    turn: Turn,
    began: Instant,
    /// Which of the headset's pictures holds this frame's eyes
    drawn: Option<usize>,
    /// The HUD's panel in the play space, and whether it holds this frame's
    panel: Option<Pose>,
    hud_drawn: bool,
    /// How long the player has asked to recentre, by their buttons
    holding: f32,
    steps: Steps,
    /// The window's own camera, steadied
    steady: Option<Pose>,
    named: [&'static str; 2],
    pointer_down: bool,
}

/// The HUD's panel a player points at when it is asked to be.
fn on_panel(aim: &Pose, panel: &Pose, size: [f32; 2]) -> Option<([f32; 2], Point<Real>)> {
    let from = panel.inverse_transform_point(&Point::from(aim.translation.vector));
    let way = panel.rotation.inverse() * state::forward(aim);
    // The panel faces +Z of its own pose, toward the player
    if way.z > -1e-3 || from.z <= 0.0 {
        return None;
    }
    let hit = from + way * (from.z / -way.z);
    let at = [hit.x / size[0] + 0.5, 0.5 - hit.y / size[1]];
    at.iter()
        .all(|c| (0.0..=1.0).contains(c))
        .then(|| (at, panel * Point::new(hit.x, hit.y, 0.0)))
}

impl VrHeadset {
    pub fn new(runtime: Box<dyn Runtime>, settings: Settings, resources: &mut Resources) -> Self {
        resources.insert(VrState::default());
        resources.insert(VrAsk::default());
        resources.insert(VrStats::default());
        Self {
            runtime,
            settings,
            made: None,
            room: Room::default(),
            centre: None,
            turn: Turn::default(),
            began: Instant::now(),
            drawn: None,
            panel: None,
            hud_drawn: false,
            holding: 0.0,
            steps: Steps::default(),
            steady: None,
            named: ["", ""],
            pointer_down: false,
        }
    }

    /// The runtime beneath, for a test.
    pub fn runtime(&self) -> &dyn Runtime {
        self.runtime.as_ref()
    }

    /// The room as the play space has it, into the run's state.
    fn tell(&self, state: &mut VrState, hands: bool) {
        let back = self.centre.unwrap_or_else(Pose::identity).inverse();
        state.head = self.room.head.seen_from(&back);
        if let Some(eyes) = self.room.eyes {
            let head = self.room.head.pose.inverse();
            state.lenses = eyes.map(|eye| state::Lens {
                pose: head * eye.pose,
                fov: eye.fov,
            });
        }
        if hands {
            for (to, from) in state.hands.iter_mut().zip(&self.room.hands) {
                let (grip, aim) = (from.grip.seen_from(&back), from.aim.seen_from(&back));
                // A hand out of sight stays where it was last seen
                let kept = (to.grip, to.aim);
                *to = from.clone();
                to.grip = grip;
                to.aim = aim;
                if !grip.seen {
                    to.grip.pose = kept.0.pose;
                }
                if !aim.seen {
                    to.aim.pose = kept.1.pose;
                }
            }
        }
    }

    /// The player's middle and front are where the head is now.
    fn recenter(&mut self, state: &mut VrState) {
        self.centre = Some(standing(&self.room.head.pose));
        self.panel = None;
        self.steady = None;
        state.head_height = self.room.head.pose.translation.y;
        self.tell(state, true);
    }

    /// The panel, drawn after where the head looks: it hangs in the air and
    /// comes along, and while it is pointed at it stays.
    fn follow_panel(&mut self, state: &VrState, seconds: f32) -> Pose {
        let hud = self.settings.hud;
        let head = state.head.pose.translation.vector;
        let level = yaw_turn(yaw_of(&state.head.pose.rotation));
        let at = head + level * vector![0.0, -hud.drop, -hud.distance];
        let wanted = Pose::from_parts(at.into(), level);
        let pose = match self.panel {
            None => wanted,
            Some(now) if state.pointer => now,
            Some(now) => now.lerp_slerp(&wanted, 1.0 - (-seconds * 6.0).exp()),
        };
        self.panel = Some(pose);
        pose
    }

    /// How large the panel is for a window of this shape.
    fn panel_size(&self, window: (f32, f32)) -> [f32; 2] {
        let w = self.settings.hud.width;
        [w, w * window.1.max(1.0) / window.0.max(1.0)]
    }

    /// A hand that points at the HUD is its mouse.
    fn point(&mut self, state: &mut VrState, input: &mut flint_runtime::InputState) {
        state.pointing = None;
        let panel = self.panel.filter(|_| state.pointer);
        let window = input.screen_size();
        let size = self.panel_size((window.0 as f32, window.1 as f32));
        // The right hand's word is taken first
        let hit = panel.and_then(|panel| {
            [Side::Right, Side::Left].into_iter().find_map(|side| {
                let hand = state.hand(side);
                let (at, on) = on_panel(&hand.aim.pose, &panel, size)?;
                hand.aim.seen.then_some((side, at, on))
            })
        });
        let Some((side, at, on)) = hit else {
            if std::mem::take(&mut self.pointer_down) {
                input.process_mouse_button_up(0);
            }
            return;
        };
        state.pointing = Some((side, state.origin * on));
        input.process_mouse_move(
            at[0] as f64 * window.0 as f64,
            at[1] as f64 * window.1 as f64,
        );
        let hand = state.hand(side);
        if hand.pressed(Act::Trigger) {
            self.pointer_down = true;
            input.process_mouse_button_down(0);
        } else if self.pointer_down && !hand.held(Act::Trigger) {
            self.pointer_down = false;
            input.process_mouse_button_up(0);
        }
    }

    fn scale(&self) -> f32 {
        match self.settings.scale {
            Scale::Fixed(_) => 1.0,
            Scale::Auto => self.steps.scale(),
        }
    }
}

impl Headset for VrHeadset {
    fn gpu(&mut self) -> Result<Option<GpuParts>> {
        self.runtime.gpu()
    }

    fn start(&mut self, gpu: HeadsetGpu) -> Result<()> {
        let full = match self.settings.scale {
            Scale::Fixed(s) => s,
            Scale::Auto => 1.0,
        };
        let screen = self.runtime.start(gpu, full, self.settings.hertz)?;
        let blit = Blit::new(gpu.device);
        let mut parts = Vec::new();
        let mut part = |size: (u32, u32), label: &str| {
            let source = || {
                let picture = blit::picture(gpu.device, label, size, gpu.format);
                blit.source(gpu.device, picture.create_view(&Default::default()))
            };
            parts.push(Part {
                views: Default::default(),
                sources: [source(), source()],
                size,
            });
        };
        match self.settings.foveation.parts() {
            Some((share, edge)) => {
                let side = |s: u32| ((s as f32 * edge).round() as u32).max(8);
                part((side(screen.size.0), side(screen.size.1)), "Eye Edge");
                // Every eye's middle is one size: only where it is differs
                let even = state::Fov::even(90.0);
                part(eyes::middle(&even, screen.size, share).size, "Eye Middle");
            }
            None if screen.format != gpu.format => part(screen.size, "Eye"),
            None => {}
        }
        self.made = Some(Made {
            device: gpu.device.clone(),
            queue: gpu.queue.clone(),
            format: gpu.format,
            size: screen.size,
            pictures: screen
                .pictures
                .into_iter()
                .map(|eyes| eyes.map(|view| blit.source(gpu.device, view)))
                .collect(),
            shown_format: screen.format,
            blit,
            parts,
            views: Default::default(),
            clock: GpuClock::new(gpu.device, gpu.queue),
            hud: None,
        });
        tracing::info!(
            target: "player",
            "each eye {}x{} {:?}{}",
            screen.size.0,
            screen.size.1,
            screen.format,
            match self.settings.foveation.parts() {
                Some(_) => ", its edge drawn with fewer pixels",
                None => "",
            }
        );
        Ok(())
    }

    fn begin_frame(&mut self, frame: &mut HeadsetFrame) {
        let asked = Instant::now();
        let stepped = frame.frame_step.is_some();
        self.turn = self.runtime.begin(frame.time, stepped, &mut self.room);
        self.began = Instant::now();
        self.drawn = None;
        self.hud_drawn = false;
        if let Some(made) = &mut self.made {
            made.blit.new_frame();
        }
        if self.turn.quit {
            *frame.quit = true;
        }
        let Some(mut state) = frame.resources.remove::<VrState>() else {
            return;
        };
        if let Some(asked) = frame.resources.get::<VrAsk>() {
            asked.with(|a| {
                state.recenter |= std::mem::take(&mut a.recenter);
                state.pointer = a.pointer.take().unwrap_or(state.pointer);
            });
        }
        state.shown = self.turn.shown;
        state.focused = self.turn.focused;
        // A turn with no refresh of its own (the headset is off the head)
        // keeps the last
        let period = match (self.turn.period, frame.frame_step) {
            (Some(period), _) => period,
            (None, Some(step)) => step,
            (None, None) => 1.0 / (state.hertz as f64).max(1.0),
        };
        state.hertz = (1.0 / period) as f32;
        // Once the head is first seen, and whenever the player asks
        let seen = self.room.head.seen;
        let again = state.recenter || self.turn.recentered;
        if seen && (self.centre.is_none() || again) {
            state.recenter = false;
            self.recenter(&mut state);
        } else {
            self.tell(&mut state, true);
        }
        let seconds = match self.turn.since {
            s if s > 0.0 => (s as f32).min(0.1),
            _ => period as f32,
        };
        if self.settings.recenter_hold > 0.0 {
            // Most controllers have one menu button between them, and an
            // Index has none: both its sticks pressed in do
            let held = |act| Side::BOTH.map(|side| state.hand(side).held(act));
            let asks = held(Act::Menu) != [false; 2] || held(Act::StickClick) == [true; 2];
            let was = self.holding;
            self.holding = match asks {
                true => was + seconds,
                false => 0.0,
            };
            let hold = self.settings.recenter_hold;
            if was < hold && self.holding >= hold {
                state.recenter();
            }
        }
        for side in Side::BOTH {
            let name = state.hand(side).controller;
            if name != self.named[side as usize] {
                self.named[side as usize] = name;
                if !name.is_empty() {
                    tracing::info!(target: "player", "{} hand: {name}", side.name());
                }
            }
        }
        if self.settings.hud.shown {
            self.follow_panel(&state, seconds);
        }
        self.point(&mut state, frame.input);
        if self.settings.gamepad {
            state::as_gamepad(&state.hands, frame.input);
        }
        frame.resources.insert(state);

        if let Some(stats) = frame.resources.get_mut::<VrStats>() {
            stats.wait_ms = (self.began - asked).as_secs_f32() * 1000.0;
            stats.hertz = (1.0 / period) as f32;
            stats.gpu_ms = self.made.as_mut().and_then(|m| m.clock.as_mut()?.read());
            // The turns are whole refreshes apart: one apart is on time
            let missed = match self.turn.period {
                Some(period) => ((self.turn.since / period).round() as u64).saturating_sub(1),
                None => 0,
            };
            stats.missed += missed;
            if self.settings.scale == Scale::Auto && self.turn.shown {
                let refresh = 1000.0 / stats.hertz;
                self.steps.frame(stats.gpu_ms, missed > 0, refresh);
            }
            stats.scale = self.scale();
            stats.size = self.made.as_ref().map_or((0, 0), |m| m.size);
        }
    }

    fn refresh_period(&self) -> Option<f64> {
        self.turn.period
    }

    fn place_camera(&mut self, camera: &mut Camera, resources: &mut Resources) {
        let Some(state) = resources.get_mut::<VrState>() else {
            return;
        };
        if !state.has_rig {
            // The scene's own camera is where the seated head rests
            let at = camera.position;
            let f = camera.target - camera.position;
            let look = vector![f.x, f.y, f.z];
            let up = vector![camera.up.x, camera.up.y, camera.up.z];
            let turned = match look.norm() > 1e-6 && look.cross(&up).norm() > 1e-6 {
                // `look_at` turns +Z to the way it is given
                true => Rotation::face_towards(&-look, &up),
                false => Rotation::identity(),
            };
            let turned = match self.settings.follow {
                Follow::Full => turned,
                Follow::Yaw => yaw_turn(yaw_of(&turned)),
            };
            state.origin = Pose::from_parts(Translation::new(at.x, at.y, at.z), turned)
                * Pose::translation(0.0, -state.head_height, 0.0);
        }
        let head = state.head_in_world().pose;
        // The window's own view of the scene is easier to watch than a head
        let shown = match (self.settings.window, self.steady) {
            (Spectator::Camera, Some(was)) => {
                let t = 1.0 - (-10.0 / state.hertz.max(1.0)).exp();
                was.lerp_slerp(&head, t)
            }
            _ => head,
        };
        self.steady = Some(shown);
        eyes::place(camera, &shown);
        camera.ndc_offset = [0.0, 0.0];
    }

    fn draw(&mut self, draw: &mut HeadsetDraw) {
        if !self.turn.shown {
            return;
        }
        // The head has moved since the frame began: drawn where it is now
        self.runtime.late(&mut self.room);
        let scale = self.scale();
        let Some(state) = draw.resources.get_mut::<VrState>() else {
            return;
        };
        self.tell(state, false);
        let (head, lenses) = (state.head_in_world().pose, state.lenses);
        let Some(picture) = self.runtime.picture() else {
            return;
        };
        let Some(made) = &mut self.made else { return };
        let Some(targets) = made.pictures.get(picture) else {
            return;
        };
        let near = self.settings.near;
        let both = eyes::camera_of_both(draw.camera, &head, &lenses, near);
        let (device, queue) = (draw.gpu.device, draw.gpu.queue);
        let mut took = [0.0; 2];
        let mut timed = None;
        for eye in 0..2 {
            let began = Instant::now();
            let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some(["Left Eye", "Right Eye"][eye]),
            });
            if let (0, Some(clock)) = (eye, &made.clock) {
                clock.mark(&mut encoder, 0);
            }
            let lens = &lenses[eye];
            let pose = head * lens.pose;
            let target = &targets[eye];
            // The first view of the frame fits the shadows to both eyes and
            // settles the exposure, and every other takes them
            if made.parts.is_empty() {
                let camera = eyes::camera_of(draw.camera, &pose, &lens.fov, near);
                let (first, view) = pair(&mut made.views, eye);
                draw.renderer.encode_eye(
                    device,
                    queue,
                    &mut encoder,
                    view,
                    first,
                    &EyeTarget {
                        view: &target.view,
                        size: made.size,
                        scale,
                        camera: &camera,
                        shadows: if eye == 0 {
                            EyeShadows::Fit(&both)
                        } else {
                            EyeShadows::Keep
                        },
                        timed: eye == 0,
                    },
                );
            } else {
                let share = self.settings.foveation.parts().map(|p| p.0);
                for i in 0..made.parts.len() {
                    let whole = i == 0;
                    let middle = share
                        .filter(|_| !whole)
                        .map(|share| eyes::middle(&lens.fov, made.size, share));
                    let fov = middle.map_or(lens.fov, |m| m.fov);
                    let camera = eyes::camera_of(draw.camera, &pose, &fov, near);
                    // The frame's first view is the left eye's whole
                    let (before, rest) = made.parts.split_at_mut(i);
                    let Some(part) = rest.first_mut() else { break };
                    let (own, view) = pair(&mut part.views, eye);
                    let first = match before.first_mut() {
                        Some(whole) => Some(&mut whole.views[0]),
                        None => own,
                    };
                    draw.renderer.encode_eye(
                        device,
                        queue,
                        &mut encoder,
                        view,
                        first,
                        &EyeTarget {
                            view: &part.sources[eye].view,
                            size: part.size,
                            scale,
                            camera: &camera,
                            shadows: if eye == 0 && whole {
                                EyeShadows::Fit(&both)
                            } else {
                                EyeShadows::Keep
                            },
                            timed: eye == 0 && whole,
                        },
                    );
                    let lay = match middle {
                        None => Lay::default(),
                        Some(m) => {
                            let (w, h) = (made.size.0 as f32, made.size.1 as f32);
                            Lay {
                                to: [
                                    m.at.0 as f32 / w,
                                    m.at.1 as f32 / h,
                                    m.size.0 as f32 / w,
                                    m.size.1 as f32 / h,
                                ],
                                fade: 0.12,
                                ..Default::default()
                            }
                        }
                    };
                    made.blit.lay(
                        device,
                        queue,
                        &mut encoder,
                        &part.sources[eye],
                        (&target.view, made.shown_format),
                        !whole,
                        lay,
                    );
                    // A view's uniforms are written as it is submitted
                    if i + 1 < made.parts.len() {
                        let next = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                            label: Some("Eye Middle"),
                        });
                        queue.submit([std::mem::replace(&mut encoder, next).finish()]);
                    }
                }
            }
            if let (1, Some(clock)) = (eye, &made.clock) {
                clock.mark(&mut encoder, 1);
                timed = clock.resolve(&mut encoder);
            }
            queue.submit([encoder.finish()]);
            took[eye] = began.elapsed().as_secs_f32() * 1000.0;
        }
        if let Some(clock) = &made.clock {
            clock.asked(timed);
        }
        self.drawn = Some(picture);
        if let Some(stats) = draw.resources.get_mut::<VrStats>() {
            stats.eye_ms = took;
        }
    }

    fn window(&mut self, window: &mut HeadsetWindow) -> bool {
        let (Some(made), Some(drawn)) = (&mut self.made, self.drawn) else {
            return false;
        };
        let from = match self.settings.window {
            Spectator::Camera => return false,
            Spectator::Eye => blit::cover(made.size, window.size),
            // Nothing of it: a transparent part is the cleared window
            Spectator::Off => [0.0, 0.0, 0.0, 0.0],
        };
        let to = match self.settings.window {
            Spectator::Off => [0.0; 4],
            _ => [0.0, 0.0, 1.0, 1.0],
        };
        made.blit.lay(
            window.gpu.device,
            window.gpu.queue,
            window.encoder,
            &made.pictures[drawn][0],
            (window.view, window.gpu.format),
            false,
            Lay {
                from,
                to,
                ..Default::default()
            },
        );
        true
    }

    fn hud_target(
        &mut self,
        gpu: HeadsetGpu,
        encoder: &mut wgpu::CommandEncoder,
        size: (u32, u32),
        format: wgpu::TextureFormat,
    ) -> Option<wgpu::TextureView> {
        if !self.settings.hud.shown || !self.turn.shown {
            return None;
        }
        let made = self.made.as_mut()?;
        let fits = |h: &Hud| h.size == size && h.format == format;
        if !made.hud.as_ref().is_some_and(fits) {
            let picture = blit::picture(gpu.device, "VR HUD", size, format);
            let view = picture.create_view(&Default::default());
            made.hud = Some(Hud {
                source: made.blit.source(gpu.device, view),
                size,
                format,
            });
        }
        let hud = made.hud.as_ref()?;
        encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("VR HUD Clear"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &hud.source.view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        self.hud_drawn = true;
        Some(hud.source.view.clone())
    }

    fn hud_drawn(&mut self, encoder: &mut wgpu::CommandEncoder, window: &wgpu::TextureView) {
        let Some(made) = &mut self.made else { return };
        let Some(hud) = &made.hud else { return };
        let (device, queue) = (made.device.clone(), made.queue.clone());
        made.blit.lay(
            &device,
            &queue,
            encoder,
            &hud.source,
            (window, hud.format),
            true,
            Lay::default(),
        );
        let gpu = HeadsetGpu {
            device: &device,
            queue: &queue,
            format: made.format,
        };
        if let Some(panel) = self.runtime.hud(gpu, hud.size) {
            made.blit.lay(
                &device,
                &queue,
                encoder,
                &hud.source,
                (panel, made.shown_format),
                false,
                Lay {
                    hud: true,
                    ..Default::default()
                },
            );
        }
    }

    fn end_frame(&mut self, gpu: HeadsetGpu, resources: &mut Resources) {
        if let Some(asked) = resources.get::<VrAsk>() {
            for buzz in asked.with(|a| std::mem::take(&mut a.buzzes)) {
                self.runtime.buzz(&buzz);
            }
        }
        if let Some(state) = resources.get_mut::<VrState>() {
            for buzz in state.buzzes.drain(..) {
                self.runtime.buzz(&buzz);
            }
        }
        let panel = self.panel.filter(|_| self.hud_drawn).map(|pose| {
            let shape = self
                .made
                .as_ref()
                .and_then(|m| m.hud.as_ref())
                .map_or((1, 1), |h| h.size);
            Panel {
                pose: self.centre.unwrap_or_else(Pose::identity) * pose,
                size: self.panel_size((shape.0 as f32, shape.1 as f32)),
            }
        });
        self.runtime.end(gpu, panel);
        if let Some(stats) = resources.get_mut::<VrStats>() {
            stats.cpu_ms = self.began.elapsed().as_secs_f32() * 1000.0;
            if self.turn.shown {
                stats.frame();
            }
        }
    }

    fn exit_report(&self, resources: &Resources, report: &mut ExitReport) {
        if let Some(stats) = resources.get::<VrStats>() {
            for line in stats.lines(&self.runtime.name()) {
                report.line(line);
            }
        }
    }

    fn finish(&mut self) {
        // What is drawn with goes before what made it
        self.made = None;
        self.runtime.finish();
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

/// An eye's view, and the first's when it isn't the first.
fn pair(views: &mut [EyeView; 2], eye: usize) -> (Option<&mut EyeView>, &mut EyeView) {
    let [left, right] = views;
    match eye {
        0 => (None, left),
        _ => (Some(left), right),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_hand_points_where_the_panel_is() {
        let panel = Pose::translation(0.0, 1.5, -2.0);
        let aim = Pose::translation(0.0, 1.5, 0.0);
        let (at, on) = on_panel(&aim, &panel, [2.0, 1.0]).unwrap();
        assert_eq!(at, [0.5, 0.5]);
        assert!((on.z + 2.0).abs() < 1e-5);
        // Up and to the left is toward the picture's corner
        let (at, _) = on_panel(&Pose::translation(-0.5, 1.75, 0.0), &panel, [2.0, 1.0]).unwrap();
        assert!((at[0] - 0.25).abs() < 1e-5 && (at[1] - 0.25).abs() < 1e-5);
        // Past its edge, and turned away from it, it is on nothing
        assert!(on_panel(&Pose::translation(3.0, 1.5, 0.0), &panel, [2.0, 1.0]).is_none());
        let back = Pose::new(vector![0.0, 1.5, 0.0], vector![0.0, 3.1, 0.0]);
        assert!(on_panel(&back, &panel, [2.0, 1.0]).is_none());
    }
}
