//! ADR 0148's done-when, as `flint playtest --vr sim` runs it: the vr
//! package's example, Hand Room, played in the simulated headset by its
//! track (a beanbag thrown at a stack, a walk to the wall, a climb hand over
//! hand to the ledge, a teleport down) and judged by its referee.
//!
//! It plays through `flint_player::playtest`, the player's own frame loop,
//! with no window, GPU or headset. What a real one draws is
//! `packages/vr/crates/flint-vr/tests`'.

use flint_player::{packages, playtest, PlaytestOptions, PlaytestReport};
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// The Hand Room with these flags; `None` in a build without the package.
fn play(flags: &[&str], referee: Option<&Path>) -> Option<PlaytestReport> {
    if !packages::registry().has("vr") {
        eprintln!("skipped: this build's launcher has no vr package");
        return None;
    }
    let room = root().join("packages/vr/examples/hand_room/hand_room.scene.toml");
    let mut options = PlaytestOptions::new(room.to_string_lossy().into_owned());
    options.schemas = vec![root().join("schemas").to_string_lossy().into_owned()];
    options.test_scripts = referee.into_iter().map(Path::to_path_buf).collect();
    options.timeout = referee.map(|_| 20.0);
    options.exit_after = referee.is_none().then_some(1.0);
    let line = std::iter::once("playtest").chain(flags.iter().copied());
    let matches = packages::player_flags(clap::Command::new("playtest")).get_matches_from(line);
    options.packages = packages::read_player_flags(&matches).unwrap();
    Some(playtest(&options))
}

#[test]
fn the_example_is_thrown_climbed_and_teleported_through() {
    let playtests = root().join("packages/vr/examples/hand_room/playtests");
    let track = playtests.join("tour.track.toml");
    let flags = ["--vr", "sim", "--vr-track", &track.to_string_lossy()];
    let Some(report) = play(&flags, Some(&playtests.join("referee.rhai"))) else {
        return;
    };
    assert!(
        report.passed,
        "the referee passes the tour: {:#?}",
        report.failures
    );
}

/// The same scene on a screen: nothing of the headset is there, and nothing
/// a script asks of it fails.
#[test]
fn the_example_plays_with_no_headset() {
    let Some(report) = play(&["--vr", "off"], None) else {
        return;
    };
    assert!(report.passed, "{:#?}", report.failures);
    assert!(
        report.warnings.messages.is_empty(),
        "{:#?}",
        report.warnings
    );
}
