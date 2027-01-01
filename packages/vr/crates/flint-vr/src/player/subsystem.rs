//! The player in the room: a scene's `vr_rig` and its `vr_hand`s, moved by
//! the headset's state ([`VrState`]). With no headset on they stand where
//! the scene put them and cost a test a frame.

use super::body::{arc, Arc, Body, Move, Tuning, Turn};
use super::hands::{write_rig, Hands, Happened};
use super::state::{forward, yaw_of, Buzz, Side, VrAsk, VrState};
use crate::{VR_HAND, VR_RIG};
use flint_core::components::TRANSFORM;
use flint_core::world_line::WorldLine;
use flint_core::{EntityId, Vec3};
use flint_ecs::FlintWorld;
use flint_package::{FixedCtx, FrameCtx, Resources, SceneCtx, Stage, StageCtx, Subsystem};
use flint_physics::engine::prelude::*;
use flint_physics::PhysicsSystem;
use flint_render::FrameInputs;
use flint_runtime::{EventBus, Eye, GameEvent, PlayerView};
use std::f32::consts::TAU;
use toml::Value;

/// The subsystem's name: what a game state's policy may pause it by.
pub const NAME: &str = "vr";

/// A scene's player and hands.
pub struct VrPlayer {
    rig: Option<EntityId>,
    body: Body,
    hands: Hands,
    looked_at: EntityId,
    /// The transform last written: another is a script's word for where the
    /// player goes
    wrote: Option<[f32; 3]>,
    /// The turning stick is out: it turns once until it comes back
    turned: bool,
    arc: Option<Arc>,
    lines: Vec<WorldLine>,
    said: bool,
    shown: bool,
}

pub fn for_scene(ctx: &mut SceneCtx) -> Option<Box<dyn Subsystem>> {
    let has = |c: &str| !ctx.world.entities_with_component(c).is_empty();
    if !has(VR_RIG) && !has(VR_HAND) {
        return None;
    }
    if ctx.resources.get::<VrState>().is_none() && ctx.capture.is_none() {
        tracing::info!(
            target: "player",
            "this scene is for a headset, and none is on: `--vr` plays in one, `--vr sim` in a simulated one"
        );
    }
    Some(Box::new(VrPlayer::new(ctx.world)))
}

impl VrPlayer {
    pub fn new(world: &FlintWorld) -> Self {
        let mut player = Self {
            rig: None,
            body: Body::default(),
            hands: Hands::default(),
            looked_at: EntityId::from_raw(0),
            wrote: None,
            turned: false,
            arc: None,
            lines: Vec::new(),
            said: false,
            shown: false,
        };
        player.find(world);
        player
    }

    fn find(&mut self, world: &FlintWorld) {
        let rigs = world.entities_with_component(VR_RIG);
        self.rig = rigs.first().copied();
        if rigs.len() > 1 && !std::mem::replace(&mut self.said, true) {
            tracing::warn!("a scene has one player in the headset: the first vr_rig is it");
        }
        self.hands.find(world);
        self.looked_at = world.next_id();
    }

    /// The body, for a test.
    pub fn body(&self) -> &Body {
        &self.body
    }

    pub fn hands(&self) -> &Hands {
        &self.hands
    }

    /// Where the rig's transform says the player is, when it isn't where
    /// they were left: the scene's start, or a script's word.
    fn moved_by_hand(&self, world: &FlintWorld, rig: EntityId) -> Option<([f32; 3], f32)> {
        let v = world.view(rig, TRANSFORM);
        let at = v.vec3("position", [0.0; 3]);
        let same = |was: &[f32; 3]| was.iter().zip(at).all(|(a, b)| (a - b).abs() < 1e-4);
        if self.wrote.as_ref().is_some_and(same) {
            return None;
        }
        Some((at, v.vec3("rotation", [0.0; 3])[1].to_radians()))
    }

    /// The frame's sticks: what happens once, and not each step.
    fn sticks(
        &mut self,
        state: &mut VrState,
        world: &FlintWorld,
        physics: &mut PhysicsSystem,
        bus: &mut EventBus,
        tuning: &Tuning,
        dt: f32,
    ) {
        let (walks, turns) = match tuning.left_handed {
            true => (Side::Right, Side::Left),
            false => (Side::Left, Side::Right),
        };
        let stick = state.hand(turns).stick;
        let level = stick[0].abs() > stick[1].abs();
        let yaw = match tuning.turn {
            Turn::None => 0.0,
            Turn::Smooth if stick[0].abs() > 0.15 && self.arc.is_none() => {
                -stick[0] * tuning.turn_speed * dt
            }
            Turn::Smooth => 0.0,
            Turn::Snap => {
                let out = stick[0].abs() > 0.7 && level && self.arc.is_none();
                let back = stick[0].abs() < 0.4;
                let yaw = match out && !self.turned {
                    true => -stick[0].signum() * tuning.snap,
                    false => 0.0,
                };
                self.turned = (self.turned || out) && !back;
                yaw
            }
        };
        if yaw != 0.0 {
            let by = self.body.turn(state, yaw);
            self.hands.carry(physics, world, &by);
        }

        // Thrown while the stick is out, landed as it comes back
        let side = match tuning.moves {
            Move::Teleport => {
                let out = |s: Side| state.hand(s).stick[1] > 0.7;
                match (out(walks), self.arc.is_some()) {
                    (true, _) => walks,
                    (false, true) if state.hand(walks).stick[1] > 0.3 => walks,
                    _ => turns,
                }
            }
            _ => turns,
        };
        let stick = state.hand(side).stick;
        let length = stick[0].hypot(stick[1]);
        let may = matches!(tuning.moves, Move::Teleport | Move::Both);
        let aiming = may
            && match self.arc.is_some() {
                true => length > 0.35,
                false => stick[1] > 0.7 && stick[1] > stick[0].abs(),
            };
        if aiming {
            let own = self.hands.bodies(physics);
            let aim = state.hand(side).aim.seen_from(&state.origin).pose;
            let now = arc(state, physics, &self.body, tuning, &aim, &own);
            if now.landing.is_some() != self.arc.as_ref().is_some_and(|a| a.landing.is_some()) {
                state.buzz(Buzz {
                    side,
                    strength: 0.2,
                    seconds: 0.01,
                    hertz: 0.0,
                });
            }
            self.arc = Some(now);
        } else if let Some(to) = self.arc.take().and_then(|a| a.landing) {
            let by = self.body.put(state, to, None);
            self.hands.carry(physics, world, &by);
            bus.push(event("vr_teleported", None, None));
            state.buzz(Buzz {
                side,
                strength: 0.5,
                seconds: 0.03,
                hertz: 0.0,
            });
        }
    }

    /// The lines drawn in the world: where a teleport goes, and the HUD
    /// pointed at.
    fn draw_lines(&mut self, state: &VrState) {
        self.lines.clear();
        let mut line = |a: Vector<Real>, b: Vector<Real>, color| {
            self.lines.push(WorldLine {
                a: a.into(),
                b: b.into(),
                color,
                thickness: 3.0,
            })
        };
        if let Some(arc) = &self.arc {
            let color = match arc.landing {
                Some(_) => [0.35, 0.8, 1.0, 0.9],
                None => [1.0, 0.35, 0.3, 0.7],
            };
            for two in arc.points.windows(2) {
                line(two[0], two[1], color);
            }
            if let Some(at) = arc.landing {
                let round = |i: u32| {
                    let t = i as f32 / 24.0 * TAU;
                    at + vector![t.cos() * 0.3, 0.02, t.sin() * 0.3]
                };
                for i in 0..24 {
                    line(round(i), round(i + 1), color);
                }
            }
        }
        if let Some((side, on)) = state.pointing {
            let from = state.hand(side).aim.seen_from(&state.origin).pose;
            line(from.translation.vector, on.coords, [0.9, 0.95, 1.0, 0.8]);
        }
    }

    /// How fast the walking stick asks to go, in the world.
    fn walk(&self, state: &VrState, tuning: &Tuning) -> Vector<Real> {
        if !matches!(tuning.moves, Move::Smooth | Move::Both) {
            return Vector::zeros();
        }
        let side = match tuning.left_handed {
            true => Side::Right,
            false => Side::Left,
        };
        let hand = state.hand(side);
        let [x, y] = hand.stick;
        let out = x.hypot(y);
        const DEAD: f32 = 0.15;
        if out < DEAD {
            return Vector::zeros();
        }
        let speed = ((out - DEAD) / (1.0 - DEAD)).min(1.0) * tuning.speed;
        let front = match tuning.by_hand {
            true => state.origin * hand.aim.pose,
            false => state.head_in_world().pose,
        };
        let way = super::state::yaw_turn(yaw_of(&front.rotation)) * vector![x, 0.0, -y];
        way * (speed / out)
    }
}

/// A `vr_*` event: which hand, and what it has.
fn event(name: &str, side: Option<Side>, entity: Option<EntityId>) -> GameEvent {
    let mut data = toml::Table::new();
    if let Some(side) = side {
        data.insert("hand".into(), side.name().into());
    }
    if let Some(entity) = entity {
        data.insert("entity".into(), Value::Integer(entity.raw() as i64));
    }
    GameEvent::Custom {
        name: name.to_string(),
        data: Value::Table(data),
    }
}

/// The kernel's view of the player: their head, for the listener and for
/// whoever asks where they look.
fn write_view(resources: &mut Resources, rig: EntityId, head: &super::state::Pose) {
    let (at, f) = (head.translation.vector, forward(head));
    let vec3 = |v: Vector<Real>| Vec3::new(v.x, v.y, v.z);
    if let Some(view) = resources.get_mut::<PlayerView>() {
        view.player = Some(rig);
        view.mouse_look = false;
        view.eye = Some(Eye {
            position: vec3(at),
            target: vec3(at + f),
            yaw: f.x.atan2(f.z),
            pitch: f.y.clamp(-1.0, 1.0).asin(),
            fov: None,
            roll: 0.0,
        });
    }
}

impl Subsystem for VrPlayer {
    fn name(&self) -> &'static str {
        NAME
    }

    fn update(&mut self, stage: Stage, ctx: &mut StageCtx) {
        if !matches!(stage, Stage::PreScripts | Stage::View) {
            return;
        }
        let Some(mut state) = ctx.resources.remove::<VrState>() else {
            return;
        };
        match (stage, self.rig) {
            (Stage::PreScripts, Some(_)) => {
                let plays = ctx.runs(NAME);
                let dt = ctx.clock.delta_time as f32;
                if let Some(physics) = flint_physics::of_mut(ctx.resources) {
                    self.frame(&mut state, ctx.world, physics, ctx.bus, plays, dt);
                }
            }
            (Stage::View, Some(rig)) if self.shown => {
                write_view(ctx.resources, rig, &state.head_in_world().pose);
            }
            _ => {}
        }
        ctx.resources.insert(state);
    }

    /// One step: the player, then the hands at where that put them.
    fn fixed_update(&mut self, ctx: &mut FixedCtx) {
        let Some(mut state) = ctx.resources.remove::<VrState>() else {
            return;
        };
        self.step(&mut state, ctx);
        ctx.resources.insert(state);
    }

    fn frame_inputs<'s>(&'s self, _ctx: &FrameCtx, inputs: &mut FrameInputs<'s>) {
        if !self.lines.is_empty() {
            inputs.more_lines.push(&self.lines);
        }
    }

    fn scene_unloading(&mut self, ctx: &mut SceneCtx) {
        if let Some(physics) = flint_physics::of_mut(ctx.resources) {
            self.hands.let_all_go(physics);
        }
        if let Some(state) = ctx.resources.get_mut::<VrState>() {
            state.has_rig = false;
            state.pointer = false;
        }
    }
}

impl VrPlayer {
    /// A frame's beginning: what the sticks and the hands' buttons ask.
    pub(super) fn frame(
        &mut self,
        state: &mut VrState,
        world: &FlintWorld,
        physics: &mut PhysicsSystem,
        bus: &mut EventBus,
        plays: bool,
        dt: f32,
    ) {
        let Some(rig) = self.rig else { return };
        state.has_rig = true;
        let tuning = Tuning::read(world, rig);
        // Until the first step has placed them there is no one to move, and
        // a menu pointed at has the hands
        if self.body.placed() && tuning.enabled && !state.pointer && plays {
            self.sticks(state, world, physics, bus, &tuning, dt);
            self.hands.hear(state, &tuning);
        } else {
            self.arc = None;
        }
        self.draw_lines(state);
    }

    fn step(&mut self, state: &mut VrState, ctx: &mut FixedCtx) {
        if ctx.world.next_id() != self.looked_at {
            self.find(ctx.world);
        }
        let dt = ctx.dt as f32;
        let (by_script, let_go) = match ctx.resources.get::<VrAsk>() {
            Some(ask) => ask.with(|a| (a.put.take(), std::mem::take(&mut a.let_go))),
            None => Default::default(),
        };
        let Some(physics) = flint_physics::of_mut(ctx.resources) else {
            return;
        };
        // A scene of hands alone: they are where the seated player's are
        let tuning = match self.rig {
            Some(rig) => Tuning::read(ctx.world, rig),
            None => Tuning::read(ctx.world, EntityId::from_raw(0)),
        };
        if let Some(rig) = self.rig {
            let placed = self.moved_by_hand(ctx.world, rig);
            let put = match (by_script, placed) {
                (Some((at, yaw)), _) => Some((at, yaw)),
                (None, Some((at, yaw))) => {
                    // A place written over is a place alone: the way the
                    // player faces is their own but at the start
                    Some((at, (!self.body.placed()).then_some(yaw)))
                }
                _ => None,
            };
            if let Some((at, yaw)) = put {
                let by = self.body.put(state, at.into(), yaw);
                self.hands.carry(physics, ctx.world, &by);
            }
        } else {
            self.hands.hear(state, &tuning);
        }
        for side in Side::BOTH {
            if let_go[side as usize] {
                self.hands.open(side);
            }
        }
        self.hands.grip(physics, ctx.world, state, &tuning);
        if let Some(rig) = self.rig.filter(|_| tuning.enabled) {
            let pulled = self.hands.pull(physics);
            if let Some(thrown) = self
                .hands
                .flung(pulled.is_some(), self.body.velocity)
                .map(|v| v * tuning.launch)
            {
                self.body.fall = thrown.y;
                self.body.flung = vector![thrown.x, 0.0, thrown.z];
                self.body.grounded = false;
            }
            let walk = match state.pointer {
                true => Vector::zeros(),
                false => self.walk(state, &tuning),
            };
            let mut not = self.hands.bodies(physics);
            not.extend(physics.body_of(rig));
            self.body
                .step(state, physics, &tuning, walk, pulled, &not, dt);
            let feet = self.body.feet;
            write_rig(ctx.world, rig, feet, state);
            self.wrote = Some(feet.into());
            // A body of its own goes where the player does, so what hits
            // the player meets something
            if let Some(body) = physics
                .body_of(rig)
                .and_then(|b| physics.bodies_mut().get_mut(b))
                .filter(|b| b.is_kinematic())
            {
                body.set_next_kinematic_position(super::state::Pose::from_parts(
                    feet.into(),
                    super::state::yaw_turn(yaw_of(&state.head_in_world().pose.rotation)),
                ));
            }
        }
        self.hands.drive(physics, ctx.world, state, dt);
        self.shown = true;
        if let Some(ask) = ctx.resources.get::<VrAsk>() {
            ask.with(|a| {
                a.held = Side::BOTH.map(|side| self.hands.held(side));
                a.grounded = self.body.grounded;
            });
        }
        for what in self.hands.happened.drain(..) {
            ctx.events.push(match what {
                Happened::Grabbed(side, e) => event("vr_grabbed", Some(side), Some(e)),
                Happened::Released(side, e) => event("vr_released", Some(side), Some(e)),
                Happened::Climbing(side, e) => event("vr_climbing", Some(side), Some(e)),
                Happened::LetGo(side, e) => event("vr_let_go", Some(side), Some(e)),
            });
        }
    }
}
