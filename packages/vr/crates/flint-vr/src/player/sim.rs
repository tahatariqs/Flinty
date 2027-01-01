//! A headset that isn't there: the head and the hands move by a file, or
//! stand still. Everything above it is what a real one has, so a playtest
//! walks, grabs and climbs on a machine with no headset and no runtime.
//!
//! A track (`--vr-track`, `[vr] track`) is TOML:
//!
//! ```toml
//! size = [640, 720]   # each eye's pixels
//! refresh = 90
//! loop = false
//!
//! [[key]]
//! time = 0.0
//! head = [0, 1.6, 0]          # metres, in the room
//! right = [0.2, 1.1, -0.3]
//!
//! [[key]]
//! time = 1.0
//! head_turn = [0, 45, 0]      # degrees: up, left, and tilted left
//! right = [0.2, 1.4, -0.5]
//! right_squeeze = 1.0         # from this key on
//! right_stick = [0, 1]
//! right_buttons = ["lower"]
//! ```
//!
//! What a key doesn't name is as it was. A place and a turn are reached
//! evenly between the keys that name them; a button, a stick or a squeeze
//! changes at its key.

use super::runtime::{Panel, Room, Runtime, Screen, Turn};
use super::state::{Buzz, Lens, Pose, Tracked, VrState};
use crate::profiles::Act;
use anyhow::{bail, Context, Result};
use flint_package::headset::HeadsetGpu;
use flint_physics::engine::prelude::*;

#[derive(Debug, Clone, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Track {
    #[serde(default = "size")]
    size: [u32; 2],
    #[serde(default = "refresh")]
    refresh: f64,
    #[serde(default, rename = "loop")]
    again: bool,
    #[serde(default)]
    key: Vec<Key>,
}

fn size() -> [u32; 2] {
    [1024, 1024]
}
fn refresh() -> f64 {
    90.0
}

#[derive(Debug, Clone, Default, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Key {
    time: f64,
    head: Option<[f32; 3]>,
    head_turn: Option<[f32; 3]>,
    left: Option<[f32; 3]>,
    left_turn: Option<[f32; 3]>,
    left_trigger: Option<f32>,
    left_squeeze: Option<f32>,
    left_stick: Option<[f32; 2]>,
    left_buttons: Option<Vec<String>>,
    right: Option<[f32; 3]>,
    right_turn: Option<[f32; 3]>,
    right_trigger: Option<f32>,
    right_squeeze: Option<f32>,
    right_stick: Option<[f32; 2]>,
    right_buttons: Option<Vec<String>>,
    /// The hands it has lost sight of, or the head
    unseen: Option<Vec<String>>,
}

impl Default for Track {
    fn default() -> Self {
        Self {
            size: size(),
            refresh: refresh(),
            again: false,
            key: Vec::new(),
        }
    }
}

impl Track {
    pub fn parse(text: &str) -> Result<Self> {
        let track: Track = toml::from_str(text)?;
        if track.key.windows(2).any(|k| k[1].time < k[0].time) {
            bail!("the keys are not in the order of their times");
        }
        if !(1.0..=1000.0).contains(&track.refresh) {
            bail!("refresh: {} a second is not one", track.refresh);
        }
        if track.size.iter().any(|s| !(16..=8192).contains(s)) {
            bail!("size: each side is 16 to 8192");
        }
        for key in &track.key {
            for name in [&key.left_buttons, &key.right_buttons]
                .into_iter()
                .flatten()
            {
                for name in name {
                    Act::button(name).with_context(|| {
                        format!("at {} s: no button is called `{name}`", key.time)
                    })?;
                }
            }
        }
        Ok(track)
    }

    /// The last value a key up to `time` names.
    fn held<T>(&self, time: f64, of: impl Fn(&Key) -> Option<T>) -> Option<T> {
        self.key
            .iter()
            .take_while(|k| k.time <= time)
            .filter_map(of)
            .last()
    }

    /// A value between the key that names it before `time` and the next.
    fn between(
        &self,
        time: f64,
        rest: [f32; 3],
        of: impl Fn(&Key) -> Option<[f32; 3]>,
    ) -> [f32; 3] {
        let mut from = (f64::NEG_INFINITY, rest);
        for key in &self.key {
            let Some(to) = of(key) else { continue };
            if key.time <= time {
                from = (key.time, to);
                continue;
            }
            if from.0.is_infinite() {
                return to;
            }
            let t = ((time - from.0) / (key.time - from.0)) as f32;
            return std::array::from_fn(|i| from.1[i] + (to[i] - from.1[i]) * t);
        }
        from.1
    }

    fn pose(
        &self,
        time: f64,
        rest: &Pose,
        at: impl Fn(&Key) -> Option<[f32; 3]>,
        turn: impl Fn(&Key) -> Option<[f32; 3]>,
    ) -> Pose {
        let r = rest.translation;
        let at = self.between(time, [r.x, r.y, r.z], at);
        let [up, left, tilt] = self
            .between(time, [0.0; 3], turn)
            .map(|degrees| degrees.to_radians());
        let turned = Rotation::from_axis_angle(&Vector::y_axis(), left)
            * Rotation::from_axis_angle(&Vector::x_axis(), up)
            * Rotation::from_axis_angle(&Vector::z_axis(), tilt);
        Pose::from_parts(Translation::new(at[0], at[1], at[2]), turned)
    }

    /// The same with how fast it moves, by where it is a moment later.
    fn tracked(
        &self,
        time: f64,
        rest: &Pose,
        seen: bool,
        at: impl Fn(&Key) -> Option<[f32; 3]> + Copy,
        turn: impl Fn(&Key) -> Option<[f32; 3]> + Copy,
    ) -> Tracked {
        const MOMENT: f64 = 1.0 / 1000.0;
        let pose = self.pose(time, rest, at, turn);
        let next = self.pose(time + MOMENT, rest, at, turn);
        let over = MOMENT as f32;
        Tracked {
            pose,
            velocity: (next.translation.vector - pose.translation.vector) / over,
            spin: (next.rotation * pose.rotation.inverse()).scaled_axis() / over,
            seen,
        }
    }

    fn room(&self, time: f64, room: &mut Room) {
        let time = match (self.again, self.key.last()) {
            (true, Some(last)) if last.time > 0.0 => time % last.time,
            _ => time,
        };
        // Where a person stands until a key says
        let rest = VrState::default();
        let unseen = self.held(time, |k| k.unseen.clone()).unwrap_or_default();
        let sees = |what: &str| !unseen.iter().any(|u| u == what);
        room.head = self.tracked(
            time,
            &rest.head.pose,
            sees("head"),
            |k| k.head,
            |k| k.head_turn,
        );
        room.eyes = Some(rest.lenses.map(|lens| Lens {
            pose: room.head.pose * lens.pose,
            fov: lens.fov,
        }));
        let hands = [
            self.tracked(
                time,
                &rest.hands[0].grip.pose,
                sees("left"),
                |k| k.left,
                |k| k.left_turn,
            ),
            self.tracked(
                time,
                &rest.hands[1].grip.pose,
                sees("right"),
                |k| k.right,
                |k| k.right_turn,
            ),
        ];
        for (i, grip) in hands.into_iter().enumerate() {
            let hand = &mut room.hands[i];
            hand.grip = grip;
            hand.aim = Tracked {
                pose: grip.pose * Pose::translation(0.0, 0.0, -0.05),
                ..grip
            };
            let left = i == 0;
            let number = |l: fn(&Key) -> Option<f32>, r: fn(&Key) -> Option<f32>| {
                self.held(time, if left { l } else { r })
                    .unwrap_or(0.0)
                    .clamp(0.0, 1.0)
            };
            hand.trigger = number(|k| k.left_trigger, |k| k.right_trigger);
            hand.squeeze = number(|k| k.left_squeeze, |k| k.right_squeeze);
            hand.stick = self
                .held(time, |k| if left { k.left_stick } else { k.right_stick })
                .unwrap_or([0.0; 2]);
            let held = self
                .held(time, |k| {
                    if left {
                        k.left_buttons.clone()
                    } else {
                        k.right_buttons.clone()
                    }
                })
                .unwrap_or_default();
            hand.controller = "Simulated";
            hand.set_buttons(held.iter().filter_map(|n| Act::button(n)));
        }
    }
}

/// The simulated headset.
pub struct Sim {
    track: Track,
    size: (u32, u32),
    /// When the next frame's turn comes, in a live run
    due: Option<web_time::Instant>,
    live: bool,
    last: Option<f64>,
    hud: Option<((u32, u32), wgpu::TextureView)>,
    /// What a test reads back: the pictures the eyes were drawn into, the
    /// buzzes felt, the frames shown, where the HUD's panel was
    pub pictures: Vec<wgpu::Texture>,
    pub buzzes: Vec<Buzz>,
    pub shown: u64,
    pub panel: Option<Panel>,
}

impl Sim {
    pub fn new(track: Track) -> Self {
        Self {
            size: (track.size[0], track.size[1]),
            track,
            due: None,
            live: false,
            last: None,
            hud: None,
            pictures: Vec::new(),
            buzzes: Vec::new(),
            shown: 0,
            panel: None,
        }
    }
}

impl Runtime for Sim {
    fn name(&self) -> String {
        "a simulated headset".to_string()
    }

    fn start(&mut self, gpu: HeadsetGpu, scale: f32, _hertz: f32) -> Result<Screen> {
        let side = |s: u32| ((s as f32 * scale).round() as u32).max(16);
        self.size = (side(self.track.size[0]), side(self.track.size[1]));
        let format = gpu.format;
        self.pictures = ["Simulated Left Eye", "Simulated Right Eye"]
            .map(|label| super::blit::picture(gpu.device, label, self.size, format))
            .into();
        let view = |i: usize| self.pictures[i].create_view(&Default::default());
        Ok(Screen {
            size: self.size,
            format,
            pictures: vec![[view(0), view(1)]],
        })
    }

    fn begin(&mut self, time: f64, stepped: bool, room: &mut Room) -> Turn {
        self.live = !stepped;
        let period = 1.0 / self.track.refresh;
        if self.live {
            // As a headset's would: a frame begins with a refresh
            let step = std::time::Duration::from_secs_f64(period);
            let now = web_time::Instant::now();
            let due = self.due.unwrap_or(now);
            #[cfg(not(target_arch = "wasm32"))]
            if due > now {
                std::thread::sleep(due - now);
            }
            self.due = Some(if due + step > now { due + step } else { now });
        }
        self.track.room(time, room);
        let since = self.last.map_or(0.0, |last| time - last);
        self.last = Some(time);
        Turn {
            shown: true,
            focused: true,
            period: self.live.then_some(period),
            since,
            ..Default::default()
        }
    }

    fn late(&mut self, _room: &mut Room) {}

    fn picture(&mut self) -> Option<usize> {
        (!self.pictures.is_empty()).then_some(0)
    }

    fn hud(&mut self, gpu: HeadsetGpu, size: (u32, u32)) -> Option<&wgpu::TextureView> {
        if self.hud.as_ref().is_none_or(|h| h.0 != size) {
            let picture = super::blit::picture(gpu.device, "Simulated HUD", size, gpu.format);
            self.hud = Some((size, picture.create_view(&Default::default())));
        }
        self.hud.as_ref().map(|h| &h.1)
    }

    fn buzz(&mut self, buzz: &Buzz) {
        self.buzzes.push(*buzz);
    }

    fn end(&mut self, _gpu: HeadsetGpu, panel: Option<Panel>) {
        self.shown += 1;
        self.panel = panel;
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WALK: &str = r#"
        [[key]]
        time = 0
        head = [0, 1.6, 0]
        right = [0.2, 1.0, -0.3]
        [[key]]
        time = 2
        head = [0, 1.6, -1]
        head_turn = [0, 90, 0]
        right_squeeze = 1
        right_buttons = ["lower"]
    "#;

    #[test]
    fn a_track_moves_between_its_keys_and_presses_at_them() {
        let track = Track::parse(WALK).unwrap();
        let mut room = Room::default();
        track.room(1.0, &mut room);
        assert!((room.head.pose.translation.z + 0.5).abs() < 1e-5);
        assert!((room.head.velocity.z + 0.5).abs() < 0.01);
        assert!((room.hands[1].grip.pose.translation.x - 0.2).abs() < 1e-5);
        assert!(!room.hands[1].held(Act::Squeeze));
        track.room(2.0, &mut room);
        assert!(room.hands[1].pressed(Act::Squeeze) && room.hands[1].pressed(Act::Lower));
        // Turned left: what it looks at is toward -X
        assert!(super::super::state::forward(&room.head.pose).x < -0.99);
        let eyes = room.eyes.unwrap();
        // and its left eye is then the further toward +Z
        assert!(eyes[0].pose.translation.z > eyes[1].pose.translation.z);
    }

    #[test]
    fn a_track_that_says_nothing_known_is_refused() {
        for bad in [
            "[[key]]\ntime = 0\nright_buttons = [\"laser\"]",
            "[[key]]\ntime = 1\n[[key]]\ntime = 0",
            "refresh = 0",
            "sise = [1, 1]",
        ] {
            assert!(Track::parse(bad).is_err(), "{bad}");
        }
    }
}
