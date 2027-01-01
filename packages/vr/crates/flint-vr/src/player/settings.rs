//! How a run is played in a headset: the scene's `[vr]` table
//! (`schemas/scene/vr.toml`), with the command line's `--vr` and its
//! friends over it.

use crate::VR_TABLE;
use toml::Value;

/// Which headset a run asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, clap::ValueEnum)]
pub enum Mode {
    /// None: the game on its screen
    #[default]
    Off,
    /// The one plugged in, or the run fails
    On,
    /// The one plugged in, if there is one
    Auto,
    /// A simulated one, which needs nothing
    Sim,
}

/// What the window shows while a headset is worn.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, clap::ValueEnum)]
pub enum Spectator {
    /// What the left eye sees, filling the window: it costs next to nothing
    #[default]
    Eye,
    /// The scene drawn once more from the head, steady and wide
    Camera,
    /// Nothing
    Off,
}

/// How a scene with no rig follows its own camera.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Follow {
    /// Its place and which way it faces; the floor stays level
    #[default]
    Yaw,
    /// Its tilt and its roll too: a cockpit
    Full,
}

/// How much sharper the middle of each eye is than its edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, clap::ValueEnum)]
pub enum Foveation {
    #[default]
    Off,
    Low,
    Medium,
    High,
}

impl Foveation {
    /// How wide the sharp middle is, of the eye, and the scale about it:
    /// 72, 50 and 32 in a hundred of the eye's pixels drawn. The scene's
    /// meshes are drawn once more for it, so it gains where pixels are what
    /// a frame costs.
    pub fn parts(self) -> Option<(f32, f32)> {
        match self {
            Foveation::Off => None,
            Foveation::Low => Some((0.55, 0.65)),
            Foveation::Medium => Some((0.5, 0.5)),
            Foveation::High => Some((0.4, 0.4)),
        }
    }
}

/// How many of the headset's pixels are drawn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Scale {
    /// This share of each side, over 1 for more than it asks
    Fixed(f32),
    /// As many as the frame rate allows
    Auto,
}

impl std::str::FromStr for Scale {
    type Err = String;
    fn from_str(word: &str) -> Result<Self, String> {
        if word == "auto" {
            return Ok(Scale::Auto);
        }
        match word.parse::<f32>() {
            Ok(s) if (0.25..=2.0).contains(&s) => Ok(Scale::Fixed(s)),
            _ => Err(format!(
                "`{word}`: expected auto, or a number from 0.25 to 2"
            )),
        }
    }
}

/// The player's VR flags. In a build without the package there are none.
#[derive(clap::Args, Clone, Debug, Default)]
pub struct VrArgs {
    /// Play in a headset: `on` the one plugged in (through OpenXR: SteamVR),
    /// `auto` if there is one, `sim` a simulated one. Over the scene's
    /// `[vr] mode`
    #[arg(long, value_enum, value_name = "MODE", num_args = 0..=1, default_missing_value = "on")]
    pub vr: Option<Mode>,

    /// Move the simulated headset and its hands by this file (see the VR
    /// page of the book)
    #[arg(long, value_name = "FILE")]
    pub vr_track: Option<std::path::PathBuf>,

    /// How many of the headset's pixels are drawn on each side: 0.25 to 2,
    /// or `auto` to hold the frame rate
    #[arg(long, value_name = "SCALE")]
    pub vr_scale: Option<Scale>,

    /// What the window shows while the headset is worn
    #[arg(long, value_enum, value_name = "WHAT")]
    pub vr_window: Option<Spectator>,

    /// Draw the edge of each eye with fewer pixels than its middle
    #[arg(long, value_enum, value_name = "HOW MUCH")]
    pub vr_foveation: Option<Foveation>,
}

/// Where the HUD is in the headset.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HudPanel {
    pub shown: bool,
    /// Metres before the head, how wide, and how far below its eyes
    pub distance: f32,
    pub width: f32,
    pub drop: f32,
}

/// What a run settled on.
#[derive(Debug, Clone, PartialEq)]
pub struct Settings {
    pub mode: Mode,
    pub track: Option<std::path::PathBuf>,
    pub scale: Scale,
    pub window: Spectator,
    pub foveation: Foveation,
    pub follow: Follow,
    /// The refresh rate asked for, if the headset has it: 0 leaves its own
    pub hertz: f32,
    /// The controllers are a gamepad to the game's bindings
    pub gamepad: bool,
    pub hud: HudPanel,
    /// Nothing nearer the eyes than this is drawn, in metres (a camera
    /// whose own is nearer keeps it)
    pub near: f32,
    /// The menu button, or both sticks pressed in, held this long
    /// recentres; 0 never
    pub recenter_hold: f32,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            mode: Mode::Off,
            track: None,
            scale: Scale::Fixed(1.0),
            window: Spectator::Eye,
            foveation: Foveation::Off,
            follow: Follow::Yaw,
            hertz: 0.0,
            gamepad: true,
            hud: HudPanel {
                shown: true,
                distance: 2.0,
                width: 2.0,
                drop: 0.1,
            },
            near: 0.05,
            recenter_hold: 1.0,
        }
    }
}

impl Settings {
    /// The scene's `[vr]`, the flags over it. A word no one knows is warned
    /// of and left at the default, as a component's is.
    pub fn read(tables: &toml::Table, args: Option<&VrArgs>) -> Self {
        let none = toml::Table::new();
        let table = tables
            .get(VR_TABLE)
            .and_then(Value::as_table)
            .unwrap_or(&none);
        let mut s = Settings::default();
        let word = |key: &str| table.get(key).and_then(Value::as_str);
        fn choose<T: clap::ValueEnum>(key: &str, word: Option<&str>, into: &mut T) {
            let Some(word) = word else { return };
            match T::from_str(word, false) {
                Ok(value) => *into = value,
                Err(_) => tracing::warn!("[vr] {key}: `{word}` is not one of its words"),
            }
        }
        choose("mode", word("mode"), &mut s.mode);
        choose("window", word("window"), &mut s.window);
        choose("foveation", word("foveation"), &mut s.foveation);
        match word("follow") {
            Some("full") => s.follow = Follow::Full,
            Some("yaw") | None => {}
            Some(other) => tracing::warn!("[vr] follow: `{other}` is not yaw or full"),
        }
        let number = |key: &str, default: f32| {
            let value = table.get(key).and_then(flint_core::toml_util::toml_f32);
            value.unwrap_or(default)
        };
        match table.get("scale") {
            Some(Value::String(word)) => match word.parse() {
                Ok(scale) => s.scale = scale,
                Err(e) => tracing::warn!("[vr] scale: {e}"),
            },
            Some(_) => s.scale = Scale::Fixed(number("scale", 1.0).clamp(0.25, 2.0)),
            None => {}
        }
        s.hertz = number("refresh", s.hertz).max(0.0);
        s.near = number("near", s.near).clamp(0.01, 1.0);
        s.recenter_hold = number("recenter_hold", s.recenter_hold).max(0.0);
        let flag = |key: &str, default| table.get(key).and_then(Value::as_bool).unwrap_or(default);
        s.gamepad = flag("gamepad", s.gamepad);
        s.hud = HudPanel {
            shown: flag("hud", s.hud.shown),
            distance: number("hud_distance", s.hud.distance).max(0.3),
            width: number("hud_width", s.hud.width).max(0.1),
            drop: number("hud_drop", s.hud.drop),
        };
        if let Some(track) = word("track") {
            s.track = Some(track.into());
        }
        if let Some(args) = args {
            s.mode = args.vr.unwrap_or(s.mode);
            s.scale = args.vr_scale.unwrap_or(s.scale);
            s.window = args.vr_window.unwrap_or(s.window);
            s.foveation = args.vr_foveation.unwrap_or(s.foveation);
            if let Some(track) = &args.vr_track {
                s.track = Some(track.clone());
            }
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nothing_asked_is_no_headset_and_a_flag_wins() {
        let none = Settings::read(&toml::Table::new(), None);
        assert_eq!(none, Settings::default());
        assert_eq!(none.mode, Mode::Off);
        let tables: toml::Table = toml::from_str(
            "[vr]\nmode = \"auto\"\nscale = 1\nwindow = \"camera\"\nhud_distance = 3\nfollow = \"full\"",
        )
        .unwrap();
        let scene = Settings::read(&tables, None);
        assert_eq!((scene.mode, scene.window), (Mode::Auto, Spectator::Camera));
        assert_eq!(scene.hud.distance, 3.0);
        assert_eq!(scene.follow, Follow::Full);
        let args = VrArgs {
            vr: Some(Mode::Sim),
            vr_scale: Some(Scale::Auto),
            ..Default::default()
        };
        let run = Settings::read(&tables, Some(&args));
        assert_eq!((run.mode, run.scale), (Mode::Sim, Scale::Auto));
        assert_eq!(run.window, Spectator::Camera);
    }

    #[test]
    fn a_scale_is_a_share_or_auto() {
        assert_eq!("auto".parse(), Ok(Scale::Auto));
        assert_eq!("0.8".parse(), Ok(Scale::Fixed(0.8)));
        assert!("9".parse::<Scale>().is_err());
        assert!("big".parse::<Scale>().is_err());
    }
}
