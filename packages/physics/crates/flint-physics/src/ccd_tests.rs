//! Continuous collision detection (#1765): what is fixed stops a body
//! however fast it comes, and `rigidbody.ccd` or `rigidbody.soft_ccd` keep
//! it on the near side of a thin collider that moves.
//!
//! The repro is the issue's: a ball 0.2 m across dropped from 60 m onto a
//! plate 5 cm thick whose top is at 2 m, over a floor. It meets the plate
//! at about 33 m/s, 55 cm a step: ten times the plate.

use super::*;
use flint_runtime::EventBus;

fn spawn(world: &mut FlintWorld, name: &str, text: &str) -> EntityId {
    let id = world.spawn(name).unwrap();
    let table: toml::Table = toml::from_str(text).unwrap();
    for (component, data) in table {
        world.set_component(id, &component, data).unwrap();
    }
    id
}

const RADIUS: f32 = 0.1;

/// A drop: a plate whose top is at `top`, `thickness` thick, and the height
/// the ball's centre starts at.
#[derive(Clone, Copy)]
struct Drop {
    top: f32,
    thickness: f32,
    from: f32,
    /// The plate's `body_type`
    plate: &'static str,
}

/// The issue's repro.
const ISSUE: Drop = Drop {
    top: 2.0,
    thickness: 0.05,
    from: 60.0,
    plate: "static",
};

/// And on a plate a script moves: a lift, a closing door.
const LIFT: Drop = Drop {
    from: 59.7,
    plate: "kinematic",
    ..ISSUE
};

/// Cascade's bench (flint-demos): a 2 cm glass pane at 1.2 m, dropped on
/// from its highest setting, 30 m.
const CASCADE_BENCH: Drop = Drop {
    top: 1.2,
    thickness: 0.02,
    from: 30.0,
    plate: "static",
};

/// Where the ball's centre is after four seconds, and its fastest speed:
/// the ball dropped with `ball_extra` lines under its `rigidbody`.
fn drop_on(drop: Drop, ball_extra: &str) -> (f32, f32) {
    let Drop {
        top,
        thickness,
        from,
        plate,
    } = drop;
    let mut world = FlintWorld::new();
    let mut sys = PhysicsSystem::new();
    spawn(
        &mut world,
        "floor",
        "[transform]\nposition = [0, -0.5, 0]\n[rigidbody]\nbody_type = \"static\"\n\
         [collider]\nshape = \"box\"\nsize = [20, 1, 20]\n",
    );
    let plate_y = top - thickness / 2.0;
    spawn(
        &mut world,
        "plate",
        &format!(
            "[transform]\nposition = [0, {plate_y}, 0]\n[rigidbody]\nbody_type = \"{plate}\"\n\
             [collider]\nshape = \"box\"\nsize = [4, {thickness}, 4]\n"
        ),
    );
    let ball = spawn(
        &mut world,
        "ball",
        &format!(
            "[transform]\nposition = [0, {from}, 0]\n[rigidbody]\nbody_type = \"dynamic\"\n\
             {ball_extra}[collider]\nshape = \"sphere\"\nsize = [{d}, {d}, {d}]\n",
            d = RADIUS * 2.0
        ),
    );
    sys.initialize(&mut world).unwrap();

    let mut bus = EventBus::new();
    let mut fastest = 0.0f32;
    let mut last = from;
    for _ in 0..240 {
        sys.fixed_update(&mut world, 1.0 / 60.0, &mut bus).unwrap();
        let y = world.get_transform(ball).unwrap().position.y;
        fastest = fastest.max((last - y) * 60.0);
        last = y;
    }
    eprintln!("[{ball_extra:?}] rests at y = {last:.4}, fastest {fastest:.1} m/s");
    (last, fastest)
}

/// Resting on the plate: its centre one radius over the top.
fn on(drop: Drop, y: f32) -> bool {
    (y - (drop.top + RADIUS)).abs() < 0.02
}

// ----------------------------------------------------------------------
// What is fixed stops a body without asking: the issue's repro, and
// Cascade's bench with the 30 m drop on the glass
// ----------------------------------------------------------------------

#[test]
fn a_fixed_plate_stops_the_ball_with_no_ccd_asked() {
    for drop in [ISSUE, CASCADE_BENCH] {
        for extra in ["", "ccd = true\n", "soft_ccd = 1.0\n"] {
            let (y, fastest) = drop_on(drop, extra);
            assert!(fastest > 20.0, "only reached {fastest:.1} m/s");
            assert!(
                on(drop, y),
                "y = {y:.4} with {extra:?}, not on the plate at {}",
                drop.top + RADIUS
            );
        }
    }
}

// ----------------------------------------------------------------------
// A plate that may move is one a fast body must ask about
// ----------------------------------------------------------------------

#[test]
fn without_ccd_the_ball_goes_through_a_plate_that_may_move() {
    let (y, fastest) = drop_on(LIFT, "");
    assert!(fastest > 30.0, "only reached {fastest:.1} m/s");
    assert!(
        (y - RADIUS).abs() < 0.02,
        "y = {y:.4}: the ball should have tunnelled to the floor"
    );
}

#[test]
fn with_ccd_the_ball_comes_to_rest_on_a_plate_that_may_move() {
    for extra in ["ccd = true\n", "soft_ccd = 1.0\n"] {
        let (y, _) = drop_on(LIFT, extra);
        assert!(
            on(LIFT, y),
            "y = {y:.4} with {extra:?}, not on the plate at {}",
            LIFT.top + RADIUS
        );
    }
}

#[test]
fn the_reader_passes_both_to_the_body() {
    let mut world = FlintWorld::new();
    let mut sys = PhysicsSystem::new();
    let id = spawn(
        &mut world,
        "bullet",
        "[transform]\nposition = [0, 0, 0]\n[rigidbody]\nbody_type = \"dynamic\"\n\
         ccd = true\nsoft_ccd = 0.5\n",
    );
    let plain = spawn(
        &mut world,
        "plain",
        "[transform]\nposition = [5, 0, 0]\n[rigidbody]\nbody_type = \"dynamic\"\n",
    );
    sys.initialize(&mut world).unwrap();
    let body = |e| &sys.physics_world.rigid_body_set[sys.body_of(e).unwrap()];
    assert!(body(id).is_ccd_enabled());
    assert_eq!(body(id).soft_ccd_prediction(), 0.5);
    assert!(!body(plain).is_ccd_enabled());
    assert_eq!(body(plain).soft_ccd_prediction(), 0.0);
}

/// What CCD costs (`--ignored`, run with `--release`): 400 balls rained
/// from 30 to 60 m onto Cascade's glass, 2 cm thick at 1.2 m, over a floor,
/// four seconds each way. Prints the mean step and how many stayed on the
/// glass.
#[test]
#[ignore]
fn ccd_cost() {
    for extra in ["", "soft_ccd = 1.0\n", "ccd = true\n"] {
        let mut world = FlintWorld::new();
        let mut sys = PhysicsSystem::new();
        spawn(
            &mut world,
            "floor",
            "[transform]\nposition = [0, -0.5, 0]\n[rigidbody]\nbody_type = \"static\"\n\
             [collider]\nshape = \"box\"\nsize = [40, 1, 40]\n",
        );
        spawn(
            &mut world,
            "glass",
            "[transform]\nposition = [0, 1.19, 0]\n[rigidbody]\nbody_type = \"static\"\n\
             [collider]\nshape = \"box\"\nsize = [12, 0.02, 12]\n",
        );
        let balls: Vec<EntityId> = (0..400)
            .map(|i| {
                let (x, z) = ((i % 20) as f32 * 0.5 - 4.75, (i / 20) as f32 * 0.5 - 4.75);
                let y = 30.0 + (i * 37 % 400) as f32 * 0.075;
                spawn(
                    &mut world,
                    &format!("ball{i}"),
                    &format!(
                        "[transform]\nposition = [{x}, {y}, {z}]\n[rigidbody]\n\
                         body_type = \"dynamic\"\n{extra}[collider]\nshape = \"sphere\"\n\
                         size = [0.2, 0.2, 0.2]\n"
                    ),
                )
            })
            .collect();
        sys.initialize(&mut world).unwrap();
        let mut bus = EventBus::new();
        let steps = 240;
        let t = std::time::Instant::now();
        for _ in 0..steps {
            sys.fixed_update(&mut world, 1.0 / 60.0, &mut bus).unwrap();
        }
        let us = t.elapsed().as_secs_f64() / steps as f64 * 1e6;
        let held = balls
            .iter()
            .filter(|&&b| world.get_transform(b).unwrap().position.y > 1.0)
            .count();
        eprintln!("ccd_cost [{extra:?}]: {us:.0} us a step, {held} of 400 on the glass");
    }
}
