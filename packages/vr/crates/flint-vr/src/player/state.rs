//! What the headset and the hands are doing, for everything else to read
//! ([`VrState`], a run resource): the rig, the script module and a game's
//! own subsystems. It is in the resources of a run that has a headset and
//! of no other, which is how each of them knows.

use crate::profiles::Act;
use flint_physics::engine::prelude::*;
use flint_runtime::InputState;

/// A rigid place, in metres.
pub type Pose = Isometry<Real>;

/// The way a pose looks.
pub fn forward(pose: &Pose) -> Vector<Real> {
    pose.rotation * vector![0.0, 0.0, -1.0]
}

/// A turn about the vertical.
pub fn yaw_turn(yaw: f32) -> Rotation<Real> {
    Rotation::from_axis_angle(&Vector::y_axis(), yaw)
}

/// How far a pose is turned about the vertical: 0 looks down -Z. Looking
/// straight up or down, the top of the head says it.
pub fn yaw_of(rotation: &Rotation<Real>) -> f32 {
    let f = rotation * vector![0.0, 0.0, -1.0];
    let up = rotation * vector![0.0, 1.0, 0.0];
    let level = if f.y.abs() > 0.95 {
        up * -f.y.signum()
    } else {
        f
    };
    (-level.x).atan2(-level.z)
}

/// A pose on the floor below another, turned as it is.
pub fn standing(pose: &Pose) -> Pose {
    let at = pose.translation.vector;
    Pose::from_parts(
        Translation::new(at.x, 0.0, at.z),
        yaw_turn(yaw_of(&pose.rotation)),
    )
}

/// What an eye sees, as the tangents of the angles from straight ahead:
/// left and down are below zero.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fov {
    pub left: f32,
    pub right: f32,
    pub up: f32,
    pub down: f32,
}

impl Fov {
    /// Symmetric, `degrees` each way.
    pub fn even(degrees: f32) -> Self {
        let t = (degrees.to_radians() / 2.0).tan();
        Self {
            left: -t,
            right: t,
            up: t,
            down: -t,
        }
    }

    /// The smallest that sees all either does.
    pub fn both(&self, other: &Self) -> Self {
        Self {
            left: self.left.min(other.left),
            right: self.right.max(other.right),
            up: self.up.max(other.up),
            down: self.down.min(other.down),
        }
    }
}

/// One eye: where it is beside the head, and what it sees.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lens {
    pub pose: Pose,
    pub fov: Fov,
}

/// Something the headset follows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tracked {
    pub pose: Pose,
    /// Metres and radians a second
    pub velocity: Vector<Real>,
    pub spin: Vector<Real>,
    /// Seen now: otherwise it is where it was last seen.
    pub seen: bool,
}

impl Default for Tracked {
    fn default() -> Self {
        Self {
            pose: Pose::identity(),
            velocity: Vector::zeros(),
            spin: Vector::zeros(),
            seen: false,
        }
    }
}

impl Tracked {
    /// The same, from another place.
    pub fn seen_from(&self, place: &Pose) -> Self {
        Self {
            pose: place * self.pose,
            velocity: place.rotation * self.velocity,
            spin: place.rotation * self.spin,
            seen: self.seen,
        }
    }
}

/// A hand: 0 is the left.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Side {
    Left,
    Right,
}

impl Side {
    pub const BOTH: [Side; 2] = [Side::Left, Side::Right];

    pub fn parse(word: &str) -> Option<Side> {
        match word {
            "left" => Some(Side::Left),
            "right" => Some(Side::Right),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Side::Left => "left",
            Side::Right => "right",
        }
    }

    pub fn other(self) -> Side {
        match self {
            Side::Left => Side::Right,
            Side::Right => Side::Left,
        }
    }
}

/// One hand's controller.
#[derive(Debug, Clone, Default)]
pub struct HandState {
    /// How the hand grips, and where it points
    pub grip: Tracked,
    pub aim: Tracked,
    /// 0 to 1
    pub trigger: f32,
    pub squeeze: f32,
    /// -1 to 1, up and right above zero
    pub stick: [f32; 2],
    pub pad: [f32; 2],
    buttons: u32,
    was: u32,
    /// Which controller it is ([`crate::profiles::Profile::name`]), empty
    /// while there is none.
    pub controller: &'static str,
}

/// A trigger or a squeeze counts as a press past this, and as let go under
/// [`LET_GO`].
pub const PRESSED: f32 = 0.6;
pub const LET_GO: f32 = 0.4;

impl HandState {
    /// Take what the runtime says of the buttons: a value's press is worked
    /// out here, the same for every controller.
    pub(crate) fn set_buttons(&mut self, held: impl IntoIterator<Item = Act>) {
        self.was = self.buttons;
        let mut now = held.into_iter().fold(0, |bits, act| bits | act.bit());
        for (act, value) in [(Act::Trigger, self.trigger), (Act::Squeeze, self.squeeze)] {
            let held = value >= PRESSED || (value > LET_GO && self.was & act.bit() != 0);
            now = (now & !act.bit()) | if held { act.bit() } else { 0 };
        }
        self.buttons = now;
    }

    pub fn held(&self, act: Act) -> bool {
        self.buttons & act.bit() != 0
    }

    pub fn pressed(&self, act: Act) -> bool {
        self.held(act) && self.was & act.bit() == 0
    }

    pub fn released(&self, act: Act) -> bool {
        !self.held(act) && self.was & act.bit() != 0
    }
}

/// A buzz of a controller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Buzz {
    pub side: Side,
    /// 0 to 1
    pub strength: f32,
    pub seconds: f32,
    /// Shakes a second: 0 leaves it to the controller
    pub hertz: f32,
}

/// The headset and the hands this frame. Every place is in the play space:
/// the room's floor, its middle and its front where the player last
/// recentred.
#[derive(Debug, Clone)]
pub struct VrState {
    /// The headset shows the game, and gives it its controllers
    pub shown: bool,
    pub focused: bool,
    pub head: Tracked,
    /// Each eye beside the head
    pub lenses: [Lens; 2],
    pub hands: [HandState; 2],
    /// Refreshes a second
    pub hertz: f32,
    /// Where the play space is in the world: a rig's, else laid about the
    /// scene's own camera.
    pub origin: Pose,
    /// Something in the scene places `origin`
    pub(crate) has_rig: bool,
    /// How high the head was when the player last recentred: what a seated
    /// view puts at the camera.
    pub(crate) head_height: f32,
    /// The HUD's panel stays where it is and the hand that points at it is
    /// the mouse: a menu is open
    pub pointer: bool,
    /// The hand that points at it, and where on it in the world
    pub pointing: Option<(Side, Point<Real>)>,
    /// Asked of the headset for the next frame
    pub(crate) recenter: bool,
    pub(crate) buzzes: Vec<Buzz>,
}

impl Default for VrState {
    fn default() -> Self {
        // Before anything is seen: a person standing still, hands at rest
        let lens = |x: f32| Lens {
            pose: Pose::translation(x, 0.0, 0.0),
            fov: Fov::even(95.0),
        };
        let hand = |x: f32| HandState {
            grip: Tracked {
                pose: Pose::translation(x, 1.1, -0.3),
                ..Default::default()
            },
            aim: Tracked {
                pose: Pose::translation(x, 1.1, -0.35),
                ..Default::default()
            },
            ..Default::default()
        };
        Self {
            shown: false,
            focused: false,
            head: Tracked {
                pose: Pose::translation(0.0, 1.65, 0.0),
                ..Default::default()
            },
            lenses: [lens(-0.032), lens(0.032)],
            hands: [hand(-0.22), hand(0.22)],
            hertz: 90.0,
            origin: Pose::identity(),
            has_rig: false,
            head_height: 1.65,
            pointer: false,
            pointing: None,
            recenter: false,
            buzzes: Vec::new(),
        }
    }
}

impl VrState {
    pub fn hand(&self, side: Side) -> &HandState {
        &self.hands[side as usize]
    }

    /// The head, in the world.
    pub fn head_in_world(&self) -> Tracked {
        self.head.seen_from(&self.origin)
    }

    /// The player's middle and front again, from where the head is now.
    pub fn recenter(&mut self) {
        self.recenter = true;
    }

    pub fn buzz(&mut self, buzz: Buzz) {
        if buzz.strength > 0.0 && buzz.seconds > 0.0 {
            self.buzzes.push(buzz);
        }
    }
}

/// What a script asked ([`super::module`]), until the headset or the
/// player's next step takes it, and what it may ask about the player: a run
/// resource beside [`VrState`], behind a lock since a script reads what it
/// is lent.
#[derive(Debug, Default)]
pub struct VrAsk(std::sync::Mutex<Asked>);

#[derive(Debug, Default)]
pub struct Asked {
    /// Put the player here, facing this way
    pub put: Option<([f32; 3], Option<f32>)>,
    pub let_go: [bool; 2],
    pub recenter: bool,
    pub pointer: Option<bool>,
    pub buzzes: Vec<Buzz>,
    /// What each hand has hold of, and whether the player stands
    pub held: [Option<flint_core::EntityId>; 2],
    pub grounded: bool,
}

impl VrAsk {
    pub fn with<R>(&self, f: impl FnOnce(&mut Asked) -> R) -> R {
        // A panic elsewhere leaves plain values behind it
        f(&mut self.0.lock().unwrap_or_else(|e| e.into_inner()))
    }
}

/// The pad the controllers are to a game's own bindings: numbered far past
/// any real one's.
pub const PAD: u32 = 0x5652;

/// A pad's button for each of a hand's: a game bound to a gamepad plays with
/// both hands as with one.
const PAD_BUTTONS: [&[(Act, &str)]; 2] = [
    &[
        (Act::Lower, "West"),
        (Act::Upper, "North"),
        (Act::Trigger, "LeftTrigger2"),
        (Act::Squeeze, "LeftTrigger"),
        (Act::StickClick, "LeftThumb"),
        (Act::Menu, "Start"),
        (Act::View, "Select"),
        (Act::Up, "DPadUp"),
        (Act::Down, "DPadDown"),
        (Act::Left, "DPadLeft"),
        (Act::Right, "DPadRight"),
    ],
    &[
        (Act::Lower, "South"),
        (Act::Upper, "East"),
        (Act::ExtraLower, "West"),
        (Act::ExtraUpper, "North"),
        (Act::Trigger, "RightTrigger2"),
        (Act::Squeeze, "RightTrigger"),
        (Act::StickClick, "RightThumb"),
        (Act::Menu, "Start"),
    ],
];
const PAD_STICKS: [[&str; 2]; 2] = [["LeftStickX", "LeftStickY"], ["RightStickX", "RightStickY"]];

/// The controllers as a gamepad, for the actions a game binds.
pub(crate) fn as_gamepad(hands: &[HandState; 2], input: &mut InputState) {
    for (i, hand) in hands.iter().enumerate() {
        for (act, button) in PAD_BUTTONS[i] {
            if hand.pressed(*act) {
                input.process_gamepad_button_down(PAD, *button);
            } else if hand.released(*act) {
                input.process_gamepad_button_up(PAD, *button);
            }
            let value = match act {
                Act::Trigger => hand.trigger,
                Act::Squeeze => hand.squeeze,
                _ => continue,
            };
            input.process_gamepad_button_changed(PAD, *button, value);
        }
        for (axis, value) in PAD_STICKS[i].iter().zip(hand.stick) {
            input.process_gamepad_axis(PAD, *axis, value);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_yaw_is_read_back_whatever_the_head_does() {
        for yaw in [-3.0f32, -1.2, 0.0, 0.4, 2.9] {
            for pitch in [-1.5f32, -0.6, 0.0, 0.9, 1.5] {
                let q = yaw_turn(yaw) * Rotation::from_axis_angle(&Vector::x_axis(), pitch);
                assert!(
                    (yaw_of(&q) - yaw).abs() < 1e-3,
                    "{yaw} {pitch}: {}",
                    yaw_of(&q)
                );
            }
        }
    }

    #[test]
    fn a_squeeze_is_one_press_however_it_wavers() {
        let mut hand = HandState::default();
        let mut presses = 0;
        for value in [0.0, 0.5, 0.7, 0.55, 0.5, 0.7, 0.3, 0.5, 0.65] {
            hand.squeeze = value;
            hand.set_buttons([]);
            presses += hand.pressed(Act::Squeeze) as u32;
        }
        assert_eq!(presses, 2);
        assert!(hand.held(Act::Squeeze) && !hand.held(Act::Trigger));
    }

    #[test]
    fn two_hands_are_one_gamepad() {
        let mut input = InputState::new();
        let config = r#"
            version = 1
            [actions.jump]
            kind = "button"
            bindings = [{ type = "gamepad_button", button = "South", gamepad = "any" }]
        "#;
        let config = flint_runtime::InputConfig::from_toml_str(config).unwrap();
        input.load_bindings(config).unwrap();
        let mut hands = [HandState::default(), HandState::default()];
        hands[1].set_buttons([Act::Lower]);
        as_gamepad(&hands, &mut input);
        assert!(input.is_action_just_pressed("jump"));
        input.end_frame();
        hands[1].set_buttons([]);
        as_gamepad(&hands, &mut input);
        assert!(!input.is_action_pressed("jump"));
    }
}
