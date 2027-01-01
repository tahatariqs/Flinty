//! A player in the simulated headset, in a small world of Box3D's: what
//! their hands and their sticks come to, frame by frame, in the player's
//! own order (the headset's frame, the subsystem's, physics' steps with the
//! subsystem's inside them).

use super::device::VrHeadset;
use super::settings::Settings;
use super::sim::{Sim, Track};
use super::state::{Side, VrState};
use super::subsystem::VrPlayer;
use flint_core::EntityId;
use flint_ecs::FlintWorld;
use flint_package::headset::HeadsetFrame;
use flint_package::{FixedCtx, Headset, Resources, Subsystem};
use flint_physics::engine::prelude::*;
use flint_physics::PhysicsSystem;
use flint_runtime::{EventBus, GameEvent, InputState, StateConfig};

const STEP: f64 = 1.0 / 90.0;

struct Play {
    world: FlintWorld,
    resources: Resources,
    headset: VrHeadset,
    player: VrPlayer,
    input: InputState,
    bus: EventBus,
    policy: StateConfig,
    time: f64,
    heard: Vec<String>,
}

fn put(world: &mut FlintWorld, name: &str, parts: &[(&str, &str)]) -> EntityId {
    let id = world.spawn(name.to_string()).unwrap();
    for (component, text) in parts {
        let table: toml::Table = text.parse().unwrap();
        world
            .set_component(id, component, toml::Value::Table(table))
            .unwrap();
    }
    id
}

/// A floor, and the player at its middle with both hands.
fn room(rig: &str) -> FlintWorld {
    let mut world = FlintWorld::new();
    block(&mut world, "floor", [0.0, -0.5, 0.0], [40.0, 1.0, 40.0]);
    put(
        &mut world,
        "player",
        &[("transform", "position = [0, 0, 0]"), ("vr_rig", rig)],
    );
    for side in ["left", "right"] {
        put(
            &mut world,
            side,
            &[
                ("transform", "position = [0, 1, 0]"),
                ("vr_hand", &format!("side = \"{side}\"")),
                (
                    "rigidbody",
                    "body_type = \"dynamic\"\nmass = 0.6\ngravity_scale = 0.0",
                ),
                ("collider", "shape = \"box\"\nsize = [0.08, 0.05, 0.12]"),
            ],
        );
    }
    world
}

fn block(world: &mut FlintWorld, name: &str, at: [f64; 3], size: [f64; 3]) -> EntityId {
    put(
        world,
        name,
        &[
            ("transform", &format!("position = {at:?}")),
            ("collider", &format!("shape = \"box\"\nsize = {size:?}")),
            ("rigidbody", "body_type = \"static\""),
        ],
    )
}

fn thing(
    world: &mut FlintWorld,
    name: &str,
    at: [f64; 3],
    size: [f64; 3],
    mass: f64,
    more: &[(&str, &str)],
) -> EntityId {
    let id = put(
        world,
        name,
        &[
            ("transform", &format!("position = {at:?}")),
            ("collider", &format!("shape = \"box\"\nsize = {size:?}")),
            (
                "rigidbody",
                &format!("body_type = \"dynamic\"\nmass = {mass:?}"),
            ),
        ],
    );
    for (component, text) in more {
        let table: toml::Table = text.parse().unwrap();
        world
            .set_component(id, component, toml::Value::Table(table))
            .unwrap();
    }
    id
}

impl Play {
    fn new(mut world: FlintWorld, track: &str) -> Self {
        let mut physics = PhysicsSystem::new();
        physics.initialize(&mut world).unwrap();
        let mut resources = Resources::default();
        resources.insert(physics);
        let sim = Sim::new(Track::parse(track).unwrap());
        let headset = VrHeadset::new(Box::new(sim), Settings::default(), &mut resources);
        let player = VrPlayer::new(&world);
        Self {
            player,
            world,
            resources,
            headset,
            input: InputState::new(),
            bus: EventBus::new(),
            policy: StateConfig::playing(),
            time: 0.0,
            heard: Vec::new(),
        }
    }

    fn frame(&mut self) {
        let mut quit = false;
        self.headset.begin_frame(&mut HeadsetFrame {
            input: &mut self.input,
            resources: &mut self.resources,
            time: self.time,
            frame_step: Some(STEP),
            quit: &mut quit,
        });
        let mut state = self.resources.remove::<VrState>().unwrap();
        self.player.frame(
            &mut state,
            &self.world,
            flint_physics::of_mut(&mut self.resources).unwrap(),
            &mut self.bus,
            true,
            STEP as f32,
        );
        self.resources.insert(state);
        flint_physics::of_mut(&mut self.resources)
            .unwrap()
            .begin_frame_steps(1);
        let Play {
            world,
            resources,
            player,
            input,
            bus,
            policy,
            ..
        } = self;
        PhysicsSystem::fixed_update_in(resources, world, STEP, bus, |resources, world, events| {
            player.fixed_update(&mut FixedCtx {
                world,
                dt: STEP,
                step: (0, 1),
                input,
                events,
                policy,
                resources,
            });
        })
        .unwrap();
        for event in self.bus.drain() {
            if let GameEvent::Custom { name, .. } = event {
                self.heard.push(name);
            }
        }
        self.input.end_frame();
        self.time += STEP;
    }

    fn to(&mut self, seconds: f64) {
        while self.time < seconds - 1e-9 {
            self.frame();
        }
    }

    fn state(&self) -> &VrState {
        self.resources.get().unwrap()
    }

    fn id(&self, name: &str) -> EntityId {
        self.world.get_id(name).unwrap()
    }

    fn at(&self, name: &str) -> Vector<Real> {
        let physics = flint_physics::of(&self.resources).unwrap();
        let body = physics.body_of(self.id(name)).unwrap();
        *physics.bodies().get(body).unwrap().translation()
    }

    fn head(&self) -> Vector<Real> {
        self.state().head_in_world().pose.translation.vector
    }

    fn feet(&self) -> Vector<Real> {
        self.player.body().feet
    }

    /// How far a hand's body is from the player's own.
    fn off(&self, side: Side) -> f32 {
        let hand = self.state().hand(side).grip.seen_from(&self.state().origin);
        (self.at(side.name()) - hand.pose.translation.vector).norm()
    }
}

/// The start every track has: standing, looking down -Z, hands out.
const STAND: &str = r#"
    [[key]]
    time = 0
    head = [0, 1.7, 0]
    head_turn = [0, 0, 0]
    left = [-0.2, 1.2, -0.4]
    right = [0.2, 1.2, -0.4]
"#;

fn track(more: &str) -> String {
    format!("{STAND}{more}")
}

#[test]
fn a_hand_follows_the_players_own_and_a_wall_stops_it() {
    let mut world = room("");
    block(&mut world, "wall", [0.0, 1.0, -1.0], [4.0, 2.0, 0.2]);
    let track = track(
        "[[key]]\ntime = 0.5\nright = [0.3, 1.5, -0.5]\n\
         [[key]]\ntime = 1.0\nright = [0.3, 1.5, -1.2]\n\
         [[key]]\ntime = 2.0\nright = [0.3, 1.5, -0.5]",
    );
    let mut play = Play::new(world, &track);
    play.to(0.5);
    assert!(play.off(Side::Right) < 0.03, "{}", play.off(Side::Right));
    assert!(play.off(Side::Left) < 0.01);
    play.to(1.2);
    // The player's hand is in the wall; the body is at its face
    let hand = play.at("right");
    assert!(hand.z > -0.9 && hand.z < -0.78, "{hand:?}");
    play.to(2.2);
    assert!(play.off(Side::Right) < 0.01);
}

#[test]
fn a_thing_is_taken_carried_and_thrown() {
    let mut world = room("");
    block(&mut world, "table", [0.3, 0.5, -0.5], [0.6, 1.0, 0.4]);
    thing(&mut world, "ball", [0.3, 1.05, -0.5], [0.1; 3], 0.4, &[]);
    let track = track(
        "[[key]]\ntime = 0.5\nright = [0.3, 1.08, -0.5]\n\
         [[key]]\ntime = 0.6\nright_squeeze = 1\nright = [0.3, 1.08, -0.5]\n\
         [[key]]\ntime = 1.2\nright = [0.3, 1.5, -0.3]\n\
         [[key]]\ntime = 1.4\nright = [0.3, 1.5, -0.3]\n\
         [[key]]\ntime = 1.6\nright = [0.3, 1.8, -1.1]\nright_squeeze = 0",
    );
    let mut play = Play::new(world, &track);
    play.to(1.35);
    assert_eq!(play.player.hands().held(Side::Right), Some(play.id("ball")));
    let apart = (play.at("ball") - play.at("right")).norm();
    assert!(apart < 0.1, "{apart}");
    assert!(play.at("ball").y > 1.4);
    assert!(play.off(Side::Right) < 0.02, "{}", play.off(Side::Right));
    // Thrown at 4 m/s forward and 1.5 up: it goes on as the hand did, and
    // the hand's own stop takes nothing from it
    play.to(1.65);
    assert_eq!(play.player.hands().held(Side::Right), None);
    let from = play.at("ball");
    play.to(1.85);
    let went = play.at("ball") - from;
    assert!(
        (went.z + 0.8).abs() < 0.02 && went.y.abs() < 0.05,
        "{went:?}"
    );
    assert_eq!(play.heard, ["vr_grabbed", "vr_released"]);
}

#[test]
fn what_is_heavy_is_slow_and_what_is_too_heavy_stays() {
    for (mass, lifts) in [(5.0, true), (30.0, true), (120.0, false)] {
        let mut world = room("");
        thing(&mut world, "box", [0.2, 0.2, -0.5], [0.4; 3], mass, &[]);
        let track = track(
            "[[key]]\ntime = 0.5\nright = [0.2, 0.42, -0.5]\n\
             [[key]]\ntime = 0.6\nright = [0.2, 0.42, -0.5]\nright_squeeze = 1\n\
             [[key]]\ntime = 2.0\nright = [0.2, 0.8, -0.5]",
        );
        let mut play = Play::new(world, &track);
        play.to(2.5);
        let rose = play.at("box").y - 0.2;
        assert_eq!(rose > 0.3, lifts, "{mass} kg rose {rose}");
        assert!(rose < 0.45, "{mass} kg rose {rose}");
    }
}

#[test]
fn two_hands_steer_a_long_thing_by_the_line_between_them() {
    let mut world = room("");
    block(&mut world, "table", [0.0, 0.5, -0.5], [1.4, 1.0, 0.4]);
    thing(
        &mut world,
        "pole",
        [0.0, 1.03, -0.5],
        [1.2, 0.05, 0.05],
        3.0,
        &[],
    );
    let track = track(
        "[[key]]\ntime = 0.5\nleft = [-0.4, 1.05, -0.5]\nright = [0.4, 1.05, -0.5]\n\
         [[key]]\ntime = 0.6\nleft = [-0.4, 1.05, -0.5]\nright = [0.4, 1.05, -0.5]\nleft_squeeze = 1\nright_squeeze = 1\n\
         [[key]]\ntime = 1.4\nleft = [-0.3, 1.2, -0.4]\nright = [0.3, 1.7, -0.6]",
    );
    let mut play = Play::new(world, &track);
    play.to(1.8);
    let pole = Some(play.id("pole"));
    assert_eq!(play.player.hands().held(Side::Left), pole);
    assert_eq!(play.player.hands().held(Side::Right), pole);
    let physics = flint_physics::of(&play.resources).unwrap();
    let body = physics
        .bodies()
        .get(physics.body_of(pole.unwrap()).unwrap())
        .unwrap();
    let along = body.rotation() * vector![1.0, 0.0, 0.0];
    let want = vector![0.6, 0.5, -0.2].normalize();
    assert!(along.dot(&want) > 0.995, "{along:?}");
    // The grips are 0.8 m apart on it and the hands 0.81
    for side in Side::BOTH {
        assert!(play.off(side) < 0.02, "{}", play.off(side));
    }
}

#[test]
fn a_handle_comes_to_the_hand_and_one_hand_takes_from_the_other() {
    let mut world = room("");
    block(&mut world, "table", [0.3, 0.5, -0.5], [0.6, 1.0, 0.4]);
    thing(
        &mut world,
        "hammer",
        [0.3, 1.02, -0.5],
        [0.04, 0.04, 0.3],
        1.0,
        &[(
            "vr_grab",
            "hold = \"handle\"\nhandle = [0, 0, 0.1]\ntwo_handed = false",
        )],
    );
    let track = track(
        "[[key]]\ntime = 0.5\nright = [0.3, 1.07, -0.5]\n\
         [[key]]\ntime = 0.6\nright = [0.3, 1.07, -0.5]\nright_squeeze = 1\n\
         [[key]]\ntime = 1.2\nright = [0.0, 1.5, -0.4]\n\
         [[key]]\ntime = 1.5\nright = [0.0, 1.5, -0.4]\nleft = [0.0, 1.5, -0.55]\n\
         [[key]]\ntime = 1.6\nleft = [0.0, 1.5, -0.55]\nleft_squeeze = 1\n",
    );
    let mut play = Play::new(world, &track);
    play.to(1.3);
    let physics = flint_physics::of(&play.resources).unwrap();
    let hammer = physics.body_of(play.id("hammer")).unwrap();
    let handle = physics.bodies().get(hammer).unwrap().position() * point![0.0, 0.0, 0.1];
    let off = (handle.coords - play.at("right")).norm();
    assert!(off < 0.02, "the handle is {off} from the hand");
    play.to(1.7);
    assert_eq!(play.player.hands().held(Side::Right), None);
    assert_eq!(
        play.player.hands().held(Side::Left),
        Some(play.id("hammer"))
    );
}

#[test]
fn a_wall_is_climbed_and_the_climber_is_thrown_on() {
    let mut world = room("");
    block(&mut world, "cliff", [0.0, 2.0, -0.7], [3.0, 4.0, 0.4]);
    let cliff = world.get_id("cliff").unwrap();
    world
        .set_component(cliff, "vr_climb", toml::Value::Table(Default::default()))
        .unwrap();
    // Reaches up, closes, and pulls down and back; then lets go
    let track = track(
        "[[key]]\ntime = 0.3\nright = [0.2, 1.8, -0.48]\n\
         [[key]]\ntime = 0.4\nright = [0.2, 1.8, -0.48]\nright_squeeze = 1\n\
         [[key]]\ntime = 1.2\nright = [0.2, 1.2, -0.48]\n\
         [[key]]\ntime = 1.5\nright = [0.2, 1.2, -0.48]\n\
         [[key]]\ntime = 1.7\nright = [0.2, 0.8, -0.48]\nright_squeeze = 0",
    );
    let mut play = Play::new(world, &track);
    play.to(1.45);
    assert_eq!(play.player.hands().held(Side::Right), Some(cliff));
    let feet = play.feet();
    assert!((feet.y - 0.6).abs() < 0.02, "{feet:?}");
    // The hand is where it closed, and the player's own is there too
    assert!((play.at("right").y - 1.8).abs() < 0.03);
    // (but for the wall's face, which the hand lies on and theirs is at)
    assert!(play.off(Side::Right) < 0.06, "{}", play.off(Side::Right));
    // Pulled down at 2 m/s and let go: up they go, 0.2 m more, and down
    play.to(1.72);
    assert!(!play.player.body().grounded);
    let top = play.feet().y;
    play.to(1.85);
    assert!(play.feet().y > top + 0.1, "{} {top}", play.feet().y);
    play.to(3.5);
    assert!(play.feet().y.abs() < 0.03 && play.player.body().grounded);
    assert_eq!(play.heard, ["vr_climbing", "vr_let_go"]);
}

#[test]
fn a_stick_walks_where_the_head_looks_and_stops_at_a_wall() {
    let mut world = room("speed = 2.0");
    block(&mut world, "wall", [-3.0, 1.0, 0.0], [0.2, 2.0, 10.0]);
    block(&mut world, "stair", [-1.5, 0.1, 0.0], [0.6, 0.2, 2.0]);
    let track = track(
        "[[key]]\ntime = 0.2\nhead_turn = [0, 90, 0]\nleft_stick = [0, 1]\n\
         [[key]]\ntime = 3.0\nleft_stick = [0, 0]",
    );
    let mut play = Play::new(world, &track);
    play.to(0.7);
    let feet = play.feet();
    assert!(
        (feet.x + 1.0).abs() < 0.1 && feet.z.abs() < 0.02,
        "{feet:?}"
    );
    play.to(0.95);
    assert!(
        (play.feet().y - 0.2).abs() < 0.05,
        "up the stair: {:?}",
        play.feet()
    );
    play.to(3.0);
    let feet = play.feet();
    assert!((feet.x + 2.7).abs() < 0.03, "at the wall: {feet:?}");
    assert!(feet.y.abs() < 0.03, "and down again: {feet:?}");
    // The head is over the feet, and the hands came along
    assert!((play.head() - feet - vector![0.0, 1.7, 0.0]).norm() < 0.02);
    play.to(3.2);
    // The left is at the wall, as far in as it may
    assert!(play.off(Side::Left) < 0.06 && play.off(Side::Right) < 0.02);
}

#[test]
fn a_head_put_through_a_wall_takes_the_room_with_it() {
    let mut world = room("");
    block(&mut world, "wall", [0.0, 1.0, -1.0], [4.0, 2.0, 0.2]);
    let track = track("[[key]]\ntime = 1.0\nhead = [0, 1.7, -1.5]");
    let mut play = Play::new(world, &track);
    play.to(1.2);
    assert!(play.head().z > -0.75, "{:?}", play.head());
}

#[test]
fn a_snap_turns_once_about_the_head_and_takes_what_is_held() {
    let mut world = room("snap_degrees = 45");
    block(&mut world, "table", [0.3, 0.5, -0.5], [0.6, 1.0, 0.4]);
    thing(&mut world, "ball", [0.3, 1.05, -0.5], [0.1; 3], 0.4, &[]);
    let track = track(
        "[[key]]\ntime = 0.3\nright = [0.3, 1.08, -0.5]\n\
         [[key]]\ntime = 0.4\nright = [0.3, 1.08, -0.5]\nright_squeeze = 1\n\
         [[key]]\ntime = 0.8\nright = [0.3, 1.4, -0.3]\n\
         [[key]]\ntime = 1.0\nright_stick = [1, 0]\n\
         [[key]]\ntime = 1.4\nright_stick = [0, 0]",
    );
    let mut play = Play::new(world, &track);
    play.to(0.95);
    let (head, ball) = (play.head(), play.at("ball"));
    play.to(1.3);
    assert!(
        (play.head() - head).norm() < 1e-3,
        "{:?} {head:?}",
        play.head()
    );
    // Once, to the right: what was before the player is to their left
    let (a, b) = (ball - head, play.at("ball") - head);
    let turned = b.x.atan2(-b.z) - a.x.atan2(-a.z);
    assert!((turned - 45f32.to_radians()).abs() < 0.03, "{turned}");
    assert_eq!(play.player.hands().held(Side::Right), Some(play.id("ball")));
    assert!(play.off(Side::Right) < 0.02);
}

#[test]
fn a_teleport_lands_on_open_ground_alone() {
    for blocked in [false, true] {
        let mut world = room("move = \"both\"");
        if blocked {
            // A roof too low to stand under, where the arc lands
            block(&mut world, "roof", [0.0, 1.5, -4.0], [6.0, 0.2, 4.0]);
        }
        let track = track(
            "[[key]]\ntime = 0.2\nright = [0.2, 1.2, -0.4]\nright_turn = [-15, 0, 0]\n\
             [[key]]\ntime = 0.3\nright_stick = [0, 1]\n\
             [[key]]\ntime = 0.6\nright_stick = [0, 0]",
        );
        let mut play = Play::new(world, &track);
        play.to(0.7);
        let feet = play.feet();
        if blocked {
            assert!(feet.norm() < 0.05, "{feet:?}");
            assert!(play.heard.is_empty());
        } else {
            assert!(feet.z < -2.0 && feet.y.abs() < 0.03, "{feet:?}");
            assert_eq!(play.heard, ["vr_teleported"]);
            assert!(play.off(Side::Left) < 0.02);
            assert!((play.head() - feet - vector![0.0, 1.7, 0.0]).norm() < 0.02);
        }
    }
}

#[test]
fn a_scripts_word_moves_the_player() {
    let mut play = Play::new(room(""), &track(""));
    play.to(0.2);
    let rig = play.id("player");
    let to = toml::Value::Array([3.0, 0.5, 2.0].map(toml::Value::Float).to_vec());
    play.world
        .get_components_mut(rig)
        .unwrap()
        .set_field("transform", "position", to);
    play.to(1.0);
    assert!(
        (play.feet() - vector![3.0, 0.0, 2.0]).norm() < 0.03,
        "{:?}",
        play.feet()
    );
    assert!(play.off(Side::Left) < 0.02 && play.off(Side::Right) < 0.02);
}

#[test]
fn a_body_hands_are_lost_for_is_put_right() {
    // Tracking lost and found again across the room
    let track = track(
        "[[key]]\ntime = 0.5\nright = [0.2, 1.2, -0.4]\n\
         [[key]]\ntime = 0.511\nright = [2.5, 1.2, -0.4]",
    );
    let mut play = Play::new(room(""), &track);
    play.to(0.6);
    assert!(play.off(Side::Right) < 0.02, "{}", play.off(Side::Right));
}

#[test]
fn a_menu_button_held_or_both_sticks_pressed_recentre() {
    for buttons in [
        "left_buttons = [\"menu\"]",
        "left_buttons = [\"stick_click\"]\nright_buttons = [\"stick_click\"]",
    ] {
        let track = track(&format!(
            "[[key]]\ntime = 0.3\nhead = [0.5, 1.7, 0.4]\nhead_turn = [0, 70, 0]\n\
             [[key]]\ntime = 0.5\n{buttons}"
        ));
        let mut play = Play::new(room(""), &track);
        play.to(1.3);
        let before = play.state().origin;
        play.to(1.7);
        assert_ne!(before, play.state().origin, "{buttons}");
        // Where they stood, and looking the way they began to
        let head = play.state().head_in_world().pose;
        assert!(
            super::state::forward(&head).z < -0.99,
            "{buttons}: {head:?}"
        );
    }
}
