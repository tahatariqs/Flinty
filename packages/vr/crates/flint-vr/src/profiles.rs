//! The controllers, and what each button of them does (ADR 0148).
//!
//! A game never asks which controller it has: it asks for a trigger, a
//! squeeze, a stick and a lower and an upper button, and each row here says
//! where those are on one controller. OpenXR takes a row for each controller
//! a game knows (an interaction profile) and uses the one the player holds;
//! a controller with no row of its own is shown to the game by the runtime
//! as one that has.
//!
//! The paths are the OpenXR registry's, word for word: a row with a path the
//! controller hasn't is refused whole, so
//! `tests::every_path_is_the_registrys` holds them to it. The Steam Frame's
//! are Valve's own page's, for the registry hasn't them yet.
//!
//! SteamVR passes the headsets of other makers on as the controllers they
//! come with, by their own driver's word: a Quest's are usually the Oculus
//! Touch row whichever Quest it is, a Pico's the Pico row or the Touch one
//! by which program streams to it. All of them are here, so either way the
//! buttons are right.

/// Something a hand does, whatever it holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Act {
    /// Where the hand is, as it grips
    Grip,
    /// Where it points
    Aim,
    Haptic,
    /// 0 to 1
    Trigger,
    /// The grip's own button, 0 to 1
    Squeeze,
    /// The thumbstick, or a wand's pad
    Stick,
    /// The pad beside a stick
    Pad,
    /// The lower face button: A, X
    Lower,
    /// The upper: B, Y
    Upper,
    /// The two more a Steam Frame's right hand has: X, Y
    ExtraLower,
    ExtraUpper,
    Menu,
    /// The Steam Frame's other system button
    View,
    Bumper,
    StickClick,
    PadClick,
    Up,
    Down,
    Left,
    Right,
    TriggerTouch,
    StickTouch,
    LowerTouch,
    UpperTouch,
    ThumbRest,
}

/// What an [`Act`] gives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Pose,
    Haptic,
    Value,
    Axes,
    Button,
}

impl Act {
    /// Every one, in the order their actions are made.
    pub const ALL: [Act; 25] = [
        Act::Grip,
        Act::Aim,
        Act::Haptic,
        Act::Trigger,
        Act::Squeeze,
        Act::Stick,
        Act::Pad,
        Act::Lower,
        Act::Upper,
        Act::ExtraLower,
        Act::ExtraUpper,
        Act::Menu,
        Act::View,
        Act::Bumper,
        Act::StickClick,
        Act::PadClick,
        Act::Up,
        Act::Down,
        Act::Left,
        Act::Right,
        Act::TriggerTouch,
        Act::StickTouch,
        Act::LowerTouch,
        Act::UpperTouch,
        Act::ThumbRest,
    ];

    pub fn kind(self) -> Kind {
        match self {
            Act::Grip | Act::Aim => Kind::Pose,
            Act::Haptic => Kind::Haptic,
            Act::Trigger | Act::Squeeze => Kind::Value,
            Act::Stick | Act::Pad => Kind::Axes,
            _ => Kind::Button,
        }
    }

    /// Its name to the runtime, and to a script.
    pub fn name(self) -> &'static str {
        match self {
            Act::Grip => "grip",
            Act::Aim => "aim",
            Act::Haptic => "haptic",
            Act::Trigger => "trigger",
            Act::Squeeze => "squeeze",
            Act::Stick => "stick",
            Act::Pad => "pad",
            Act::Lower => "lower",
            Act::Upper => "upper",
            Act::ExtraLower => "extra_lower",
            Act::ExtraUpper => "extra_upper",
            Act::Menu => "menu",
            Act::View => "view",
            Act::Bumper => "bumper",
            Act::StickClick => "stick_click",
            Act::PadClick => "pad_click",
            Act::Up => "up",
            Act::Down => "down",
            Act::Left => "left",
            Act::Right => "right",
            Act::TriggerTouch => "trigger_touch",
            Act::StickTouch => "stick_touch",
            Act::LowerTouch => "lower_touch",
            Act::UpperTouch => "upper_touch",
            Act::ThumbRest => "thumb_rest",
        }
    }

    /// The button of this name.
    pub fn button(name: &str) -> Option<Act> {
        Self::ALL
            .into_iter()
            .find(|a| a.name() == name && matches!(a.kind(), Kind::Button | Kind::Value))
    }

    /// Its bit in a hand's buttons.
    pub(crate) fn bit(self) -> u32 {
        1 << (self as u32)
    }
}

/// One controller: where its acts are, after `/user/hand/<left or right>`.
#[derive(Debug)]
pub struct Profile {
    /// What a person calls it
    pub name: &'static str,
    /// After `/interaction_profiles`
    pub path: &'static str,
    /// What the runtime must offer for it: nothing for one of OpenXR 1.0's.
    pub extension: Option<&'static str>,
    pub both: &'static [(Act, &'static str)],
    pub left: &'static [(Act, &'static str)],
    pub right: &'static [(Act, &'static str)],
}

/// A hand's part of a path.
pub const HANDS: [&str; 2] = ["/user/hand/left", "/user/hand/right"];

const GRIP: (Act, &str) = (Act::Grip, "/input/grip/pose");
const AIM: (Act, &str) = (Act::Aim, "/input/aim/pose");
const HAPTIC: (Act, &str) = (Act::Haptic, "/output/haptic");
const TRIGGER: (Act, &str) = (Act::Trigger, "/input/trigger/value");
const TRIGGER_TOUCH: (Act, &str) = (Act::TriggerTouch, "/input/trigger/touch");
const SQUEEZE: (Act, &str) = (Act::Squeeze, "/input/squeeze/value");
const SQUEEZE_CLICK: (Act, &str) = (Act::Squeeze, "/input/squeeze/click");
const STICK: (Act, &str) = (Act::Stick, "/input/thumbstick");
const STICK_CLICK: (Act, &str) = (Act::StickClick, "/input/thumbstick/click");
const STICK_TOUCH: (Act, &str) = (Act::StickTouch, "/input/thumbstick/touch");
const MENU: (Act, &str) = (Act::Menu, "/input/menu/click");
const THUMB_REST: (Act, &str) = (Act::ThumbRest, "/input/thumbrest/touch");
const A: (Act, &str) = (Act::Lower, "/input/a/click");
const B: (Act, &str) = (Act::Upper, "/input/b/click");
const X: (Act, &str) = (Act::Lower, "/input/x/click");
const Y: (Act, &str) = (Act::Upper, "/input/y/click");
const A_TOUCH: (Act, &str) = (Act::LowerTouch, "/input/a/touch");
const B_TOUCH: (Act, &str) = (Act::UpperTouch, "/input/b/touch");
const X_TOUCH: (Act, &str) = (Act::LowerTouch, "/input/x/touch");
const Y_TOUCH: (Act, &str) = (Act::UpperTouch, "/input/y/touch");

/// What every Touch controller has in both hands.
const TOUCH: &[(Act, &str)] = &[
    GRIP,
    AIM,
    HAPTIC,
    TRIGGER,
    TRIGGER_TOUCH,
    SQUEEZE,
    STICK,
    STICK_CLICK,
    STICK_TOUCH,
    THUMB_REST,
];
const TOUCH_LEFT: &[(Act, &str)] = &[X, Y, X_TOUCH, Y_TOUCH, MENU];
const TOUCH_RIGHT: &[(Act, &str)] = &[A, B, A_TOUCH, B_TOUCH];
/// And every Pico's.
const PICO: &[(Act, &str)] = &[
    GRIP,
    AIM,
    HAPTIC,
    TRIGGER,
    TRIGGER_TOUCH,
    SQUEEZE,
    STICK,
    STICK_CLICK,
    STICK_TOUCH,
];

/// Every controller the package knows.
pub static PROFILES: &[Profile] = &[
    Profile {
        name: "Steam Frame",
        path: "/valve/frame_controller_valve",
        extension: Some("XR_VALVE_frame_controller_interaction"),
        both: &[
            GRIP,
            AIM,
            HAPTIC,
            TRIGGER,
            TRIGGER_TOUCH,
            SQUEEZE,
            STICK,
            STICK_CLICK,
            STICK_TOUCH,
            (Act::Bumper, "/input/bumper/click"),
        ],
        // The left hand has a pad of four where the right has its letters:
        // its lower and upper are the ones under the same thumb
        left: &[
            (Act::Down, "/input/dpad_down/click"),
            (Act::Up, "/input/dpad_up/click"),
            (Act::Left, "/input/dpad_left/click"),
            (Act::Right, "/input/dpad_right/click"),
            (Act::Lower, "/input/dpad_down/click"),
            (Act::Upper, "/input/dpad_up/click"),
            (Act::LowerTouch, "/input/dpad_down/touch"),
            (Act::UpperTouch, "/input/dpad_up/touch"),
            (Act::View, "/input/view/click"),
        ],
        right: &[
            A,
            B,
            A_TOUCH,
            B_TOUCH,
            (Act::ExtraLower, "/input/x/click"),
            (Act::ExtraUpper, "/input/y/click"),
            MENU,
        ],
    },
    Profile {
        name: "Valve Index",
        path: "/valve/index_controller",
        extension: None,
        both: &[
            GRIP,
            AIM,
            HAPTIC,
            TRIGGER,
            TRIGGER_TOUCH,
            SQUEEZE,
            STICK,
            STICK_CLICK,
            STICK_TOUCH,
            A,
            B,
            A_TOUCH,
            B_TOUCH,
            (Act::Pad, "/input/trackpad"),
            (Act::ThumbRest, "/input/trackpad/touch"),
            (Act::PadClick, "/input/trackpad/force"),
        ],
        left: &[],
        right: &[],
    },
    Profile {
        name: "HTC Vive",
        path: "/htc/vive_controller",
        extension: None,
        // A wand has no stick and no letters: its pad is both, a press of
        // it the stick's click
        both: &[
            GRIP,
            AIM,
            HAPTIC,
            TRIGGER,
            SQUEEZE_CLICK,
            MENU,
            (Act::Stick, "/input/trackpad"),
            (Act::StickClick, "/input/trackpad/click"),
            (Act::StickTouch, "/input/trackpad/touch"),
        ],
        left: &[],
        right: &[],
    },
    Profile {
        name: "Oculus Touch",
        path: "/oculus/touch_controller",
        extension: None,
        both: TOUCH,
        left: TOUCH_LEFT,
        right: TOUCH_RIGHT,
    },
    Profile {
        name: "Meta Quest Touch Plus",
        path: "/meta/touch_controller_plus",
        extension: Some("XR_META_touch_controller_plus"),
        both: TOUCH,
        left: TOUCH_LEFT,
        right: TOUCH_RIGHT,
    },
    Profile {
        name: "Meta Quest Touch Pro",
        path: "/facebook/touch_controller_pro",
        extension: Some("XR_FB_touch_controller_pro"),
        both: TOUCH,
        left: TOUCH_LEFT,
        right: TOUCH_RIGHT,
    },
    Profile {
        name: "Pico Neo3",
        path: "/bytedance/pico_neo3_controller",
        extension: Some("XR_BD_controller_interaction"),
        both: PICO,
        left: &[X, Y, X_TOUCH, Y_TOUCH, MENU],
        right: &[A, B, A_TOUCH, B_TOUCH, MENU],
    },
    Profile {
        name: "Pico 4",
        path: "/bytedance/pico4_controller",
        extension: Some("XR_BD_controller_interaction"),
        both: PICO,
        left: &[X, Y, X_TOUCH, Y_TOUCH, MENU],
        right: &[A, B, A_TOUCH, B_TOUCH],
    },
    Profile {
        name: "Pico 4 Ultra",
        path: "/bytedance/pico_ultra_controller_bd",
        extension: Some("XR_BD_ultra_controller_interaction"),
        both: PICO,
        left: &[X, Y, X_TOUCH, Y_TOUCH, MENU],
        right: &[A, B, A_TOUCH, B_TOUCH],
    },
    // What a controller none of these is may be shown as
    Profile {
        name: "Generic controller",
        path: "/khr/generic_controller",
        extension: Some("XR_KHR_generic_controller"),
        both: &[
            GRIP,
            AIM,
            HAPTIC,
            TRIGGER,
            SQUEEZE,
            STICK,
            STICK_CLICK,
            (Act::Lower, "/input/primary/click"),
            (Act::Upper, "/input/secondary/click"),
        ],
        left: &[],
        right: &[],
    },
    Profile {
        name: "Simple controller",
        path: "/khr/simple_controller",
        extension: None,
        both: &[
            GRIP,
            AIM,
            HAPTIC,
            MENU,
            (Act::Trigger, "/input/select/click"),
        ],
        left: &[],
        right: &[],
    },
];

impl Profile {
    /// Its full path.
    pub fn full_path(&self) -> String {
        format!("/interaction_profiles{}", self.path)
    }

    /// Every act and its full path, in both hands.
    pub fn bindings(&self) -> Vec<(Act, String)> {
        let mut out = Vec::new();
        for (hand, own) in HANDS.iter().zip([self.left, self.right]) {
            for (act, at) in self.both.iter().chain(own) {
                out.push((*act, format!("{hand}{at}")));
            }
        }
        out
    }

    /// The one a runtime names by its full path.
    pub fn of_path(path: &str) -> Option<&'static Profile> {
        PROFILES.iter().find(|p| p.full_path() == path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    /// What each profile may be bound to, taken from the registry's
    /// `xr.xml` (1.1.67): a profile's line, then its components, `left `
    /// and `right ` before one of one hand alone.
    const REGISTRY: &str = include_str!("profiles.registry.txt");

    fn registry() -> Vec<(String, BTreeSet<String>)> {
        let mut out: Vec<(String, BTreeSet<String>)> = Vec::new();
        for line in REGISTRY.lines().filter(|l| !l.starts_with('#')) {
            match line.strip_prefix("  ") {
                None if line.is_empty() => {}
                None => out.push((line.to_string(), BTreeSet::new())),
                Some(component) => {
                    let set = &mut out.last_mut().unwrap().1;
                    let (hands, path) = match component.split_once(' ') {
                        Some(("left", path)) => (&HANDS[..1], path),
                        Some(("right", path)) => (&HANDS[1..], path),
                        _ => (&HANDS[..], component),
                    };
                    for hand in hands {
                        set.insert(format!("{hand}{path}"));
                    }
                }
            }
        }
        out
    }

    #[test]
    fn every_path_is_the_registrys() {
        let registry = registry();
        for profile in PROFILES {
            let known = registry
                .iter()
                .find(|(path, _)| *path == profile.full_path())
                .unwrap_or_else(|| panic!("{} is not in the registry", profile.full_path()));
            for (act, path) in profile.bindings() {
                // A stick may be named whole, its x and y together
                let whole = act.kind() == Kind::Axes && known.1.contains(&format!("{path}/x"));
                assert!(
                    known.1.contains(&path) || whole,
                    "{}: {act:?} at {path}",
                    profile.name
                );
            }
        }
    }

    #[test]
    fn every_controller_can_hold_point_and_move() {
        for profile in PROFILES {
            for (hand, own) in [profile.left, profile.right].into_iter().enumerate() {
                let has = |act| profile.both.iter().chain(own).any(|(a, _)| *a == act);
                for act in [Act::Grip, Act::Aim, Act::Haptic, Act::Trigger] {
                    assert!(has(act), "{} hand {hand}: {act:?}", profile.name);
                }
                if profile.path == "/khr/simple_controller" {
                    continue;
                }
                for act in [Act::Squeeze, Act::Stick, Act::StickClick] {
                    assert!(has(act), "{} hand {hand}: {act:?}", profile.name);
                }
                if profile.path != "/htc/vive_controller" {
                    assert!(has(Act::Lower) && has(Act::Upper), "{}", profile.name);
                }
            }
        }
    }

    #[test]
    fn the_acts_are_listed_once_and_in_order() {
        for (i, act) in Act::ALL.into_iter().enumerate() {
            assert_eq!(act as usize, i);
        }
        assert_eq!(Act::button("lower"), Some(Act::Lower));
        assert_eq!(Act::button("trigger"), Some(Act::Trigger));
        assert_eq!(Act::button("grip"), None);
        assert_eq!(
            Profile::of_path("/interaction_profiles/valve/index_controller").map(|p| p.name),
            Some("Valve Index")
        );
    }
}
