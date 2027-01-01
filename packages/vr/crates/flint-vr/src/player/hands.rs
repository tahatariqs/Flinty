//! Hands with bodies of their own. A hand is a dynamic body that is asked,
//! each step, for the speed that would bring it to where the player's hand
//! is by the step's end, with no more force than the hand has. Box3D does
//! the rest: it stops at a wall, pushes what it touches, and is slow with
//! what is heavy.
//!
//! What a hand closes on is welded to it ([`PhysicsSystem::hold`]) and moved
//! with it as one rigid thing, its weight counted: two hands on one thing
//! steer it by the line between them. A wall it closes on moves the player
//! instead.

use super::body::{Takes, Tuning};
use super::state::{yaw_of, Buzz, Pose, Side, VrState};
use crate::profiles::Act;
use crate::{VR_CLIMB, VR_GRAB, VR_HAND};
use flint_core::components::TRANSFORM;
use flint_core::EntityId;
use flint_ecs::FlintWorld;
use flint_physics::engine::prelude::*;
use flint_physics::{Hold, PhysicsSystem};
use std::collections::VecDeque;
use toml::Value;

/// A hand further than this from the player's own is brought to it at once:
/// the world moved, or a wall is between them.
const LOST: f32 = 1.0;
/// The last steps a throw is looked for in: a hand slows as it opens.
const THROW: usize = 8;

/// A hand's `vr_hand`, as it is this step.
#[derive(Debug, Clone, Copy)]
struct Reach {
    force: f32,
    torque: f32,
    /// Where it holds, in its own frame, and how far about that
    palm: Point<Real>,
    reach: f32,
    /// The hand's body beside the controller's grip
    offset: Pose,
}

impl Reach {
    fn read(world: &FlintWorld, hand: EntityId, side: Side) -> Self {
        let v = world.view(hand, VR_HAND);
        let mirror = |p: [f32; 3]| match side {
            Side::Left => [-p[0], p[1], p[2]],
            Side::Right => p,
        };
        let palm = mirror(v.vec3("palm", [0.0; 3]));
        let at = mirror(v.vec3("offset", [0.0; 3]));
        let t = v.vec3("turn", [0.0; 3]).map(f32::to_radians);
        let t = match side {
            Side::Left => [t[0], -t[1], -t[2]],
            Side::Right => t,
        };
        Self {
            force: v.f32("force", 600.0).max(0.0),
            torque: v.f32("torque", 40.0).max(0.0),
            palm: Point::new(palm[0], palm[1], palm[2]),
            reach: v.f32("reach", 0.1).clamp(0.01, 1.0),
            offset: Pose::from_parts(
                Translation::new(at[0], at[1], at[2]),
                Rotation::from_euler_angles(t[0], t[1], t[2]),
            ),
        }
    }
}

/// How a thing is held: its `vr_grab`, or how anything is.
#[derive(Debug, Clone, Copy)]
struct Grip {
    handle: Option<Pose>,
    two_handed: bool,
    throw: f32,
    breaks: f32,
}

impl Grip {
    fn read(world: &FlintWorld, thing: EntityId) -> Self {
        let v = world.view(thing, VR_GRAB);
        let at = v.vec3("handle", [0.0; 3]);
        let t = v.vec3("handle_turn", [0.0; 3]).map(f32::to_radians);
        Self {
            handle: (v.choice("hold", &["free", "handle"], "free") == "handle").then(|| {
                Pose::from_parts(
                    Translation::new(at[0], at[1], at[2]),
                    Rotation::from_euler_angles(t[0], t[1], t[2]),
                )
            }),
            two_handed: v.bool("two_handed", true),
            throw: v.f32("throw_scale", 1.0).max(0.0),
            breaks: v.f32("break_distance", 0.5).max(0.05),
        }
    }
}

/// What a closed hand has.
#[derive(Debug, Clone)]
enum Has {
    Thing {
        entity: EntityId,
        hold: Hold,
        grip: Grip,
        /// How fast it went, the last few steps
        went: VecDeque<(Vector<Real>, Vector<Real>)>,
    },
    Wall {
        entity: EntityId,
        /// The hand on it, in its own frame: a wall that moves takes the
        /// player along
        at: Pose,
        /// The grip as it was laid on the wall, for how far it has moved
        order: u64,
    },
}

/// One hand.
pub struct Hand {
    pub entity: EntityId,
    pub side: Side,
    has: Option<Has>,
    /// The hand closed or opened since the last step
    close: bool,
    open: bool,
    target: Pose,
    placed: bool,
    touching: bool,
}

/// What came of a step, for the run to hear.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Happened {
    Grabbed(Side, EntityId),
    Released(Side, EntityId),
    Climbing(Side, EntityId),
    LetGo(Side, EntityId),
}

/// The player's hands.
#[derive(Default)]
pub struct Hands {
    pub hands: Vec<Hand>,
    pub happened: Vec<Happened>,
    /// Counts the holds on walls: the last one taken moves the player
    holds: u64,
    /// How fast the last holds on walls moved the player
    climbed: VecDeque<(Vector<Real>, Vector<Real>)>,
    /// What was let go of and isn't clear of its hand yet: they pass
    /// through each other till it is, or the hand would bat its own throw
    leaving: Vec<(Hold, EntityId, EntityId)>,
}

fn body_mut(physics: &mut PhysicsSystem, entity: EntityId) -> Option<&mut RigidBody> {
    let handle = physics.body_of(entity)?;
    physics
        .bodies_mut()
        .get_mut(handle)
        .filter(|b| b.is_dynamic())
}

fn body(physics: &PhysicsSystem, entity: EntityId) -> Option<&RigidBody> {
    physics.bodies().get(physics.body_of(entity)?)
}

/// Where a thing that may have no body is.
fn place_of(physics: &PhysicsSystem, entity: EntityId) -> Option<Pose> {
    if let Some(b) = body(physics, entity) {
        return Some(*b.position());
    }
    let collider = physics.collider_of(entity)?;
    Some(*physics.colliders().get(collider)?.position())
}

/// Whether two things are clear of each other, by a centimetre.
fn clear(physics: &PhysicsSystem, a: EntityId, b: EntityId) -> bool {
    let collider = |e| physics.colliders().get(physics.collider_of(e)?);
    let (Some(a), Some(b)) = (collider(a), collider(b)) else {
        return true;
    };
    contact(a.position(), a.shape(), b.position(), b.shape(), 0.01).is_none()
}

/// How fast and with what spin a throw of these last steps was: the fastest
/// of them and the two about it. A mean of them all would count the draw
/// before the throw and the hand's stop after it.
fn thrown(went: &VecDeque<(Vector<Real>, Vector<Real>)>) -> (Vector<Real>, Vector<Real>) {
    let fastest = (0..went.len())
        .max_by(|&a, &b| went[a].0.norm().total_cmp(&went[b].0.norm()))
        .unwrap_or(0);
    let about = fastest.saturating_sub(1)..(fastest + 2).min(went.len());
    let n = about.len().max(1) as f32;
    let (v, w) = about
        .map(|i| went[i])
        .fold((Vector::zeros(), Vector::zeros()), |sum, at| {
            (sum.0 + at.0, sum.1 + at.1)
        });
    (v / n, w / n)
}

impl Hands {
    /// The hands the world has: picks up new ones, drops those gone.
    pub fn find(&mut self, world: &FlintWorld) {
        let ids = world.entities_with_component(VR_HAND);
        self.hands.retain(|h| ids.contains(&h.entity));
        for &entity in ids {
            if self.hands.iter().any(|h| h.entity == entity) {
                continue;
            }
            let side = world
                .view(entity, VR_HAND)
                .choice("side", &["left", "right"], "right");
            self.hands.push(Hand {
                entity,
                side: Side::parse(side).unwrap_or(Side::Right),
                has: None,
                close: false,
                open: false,
                target: Pose::identity(),
                placed: false,
                touching: false,
            });
        }
    }

    /// The frame's presses, kept for its next step.
    pub fn hear(&mut self, state: &VrState, tuning: &Tuning) {
        let act = match tuning.grab_by_trigger {
            true => Act::Trigger,
            false => Act::Squeeze,
        };
        for hand in &mut self.hands {
            let now = state.hand(hand.side);
            if now.pressed(act) {
                hand.close = true;
                hand.open = false;
            }
            if now.released(act) {
                hand.open = true;
            }
        }
    }

    pub fn hand(&self, side: Side) -> Option<&Hand> {
        self.hands.iter().find(|h| h.side == side)
    }

    /// What a hand has hold of.
    pub fn held(&self, side: Side) -> Option<EntityId> {
        match self.hand(side)?.has.as_ref()? {
            Has::Thing { entity, .. } | Has::Wall { entity, .. } => Some(*entity),
        }
    }

    pub fn open(&mut self, side: Side) {
        for hand in self.hands.iter_mut().filter(|h| h.side == side) {
            hand.open = true;
            hand.close = false;
        }
    }

    /// Every body that is the player's: the hands', and what they hold.
    pub fn bodies(&self, physics: &PhysicsSystem) -> Vec<RigidBodyHandle> {
        let held = self.hands.iter().filter_map(|h| match &h.has {
            Some(Has::Thing { entity, .. }) => Some(*entity),
            _ => None,
        });
        self.hands
            .iter()
            .map(|h| h.entity)
            .chain(held)
            .filter_map(|e| physics.body_of(e))
            .collect()
    }

    /// The player was put elsewhere: the hands and what they hold go too.
    /// A wall is let go, and so is what is fixed to something else.
    pub fn carry(&mut self, physics: &mut PhysicsSystem, world: &FlintWorld, by: &Pose) {
        let mut moved: Vec<EntityId> = Vec::new();
        for i in 0..self.hands.len() {
            let fixed = match &self.hands[i].has {
                Some(Has::Wall { .. }) => true,
                Some(Has::Thing { entity, .. }) => {
                    world.view(*entity, flint_core::components::JOINT).exists()
                }
                None => false,
            };
            if fixed {
                self.release(physics, i);
            }
            moved.push(self.hands[i].entity);
            if let Some(Has::Thing { entity, .. }) = &self.hands[i].has {
                if !moved.contains(entity) {
                    moved.push(*entity);
                }
            }
        }
        for entity in moved {
            if let Some(body) = body_mut(physics, entity) {
                let (v, w) = (by.rotation * body.linvel(), by.rotation * body.angvel());
                body.set_position(by * body.position(), true);
                body.set_linvel(v, true);
                body.set_angvel(w, true);
            }
        }
    }

    /// Close and open what was asked to, now that the step begins.
    pub fn grip(
        &mut self,
        physics: &mut PhysicsSystem,
        world: &FlintWorld,
        state: &mut VrState,
        tuning: &Tuning,
    ) {
        for i in 0..self.hands.len() {
            self.aim(world, state, i);
            if !self.hands[i].placed {
                self.hands[i].placed = true;
                self.put(physics, i);
            }
            let gone = match &self.hands[i].has {
                Some(Has::Thing { entity, hold, .. }) => {
                    !physics.holds(*hold)
                        || !world.contains(*entity)
                        || !world.view(*entity, VR_GRAB).bool("enabled", true)
                }
                Some(Has::Wall { entity, .. }) => {
                    place_of(physics, *entity).is_none()
                        || !world.view(*entity, VR_CLIMB).bool("enabled", true)
                }
                None => false,
            };
            if gone {
                self.release(physics, i);
            }
            if std::mem::take(&mut self.hands[i].close) && self.hands[i].has.is_none() {
                self.take(physics, world, state, tuning, i);
            }
            if std::mem::take(&mut self.hands[i].open) {
                self.release(physics, i);
            }
        }
    }

    /// Where the player's own hand is, which the body goes to.
    fn aim(&mut self, world: &FlintWorld, state: &VrState, i: usize) {
        let hand = &mut self.hands[i];
        let reach = Reach::read(world, hand.entity, hand.side);
        hand.target = state.origin * state.hand(hand.side).grip.pose * reach.offset;
    }

    /// Bring a hand to its player's at once.
    fn put(&mut self, physics: &mut PhysicsSystem, i: usize) {
        let hand = &self.hands[i];
        let target = hand.target;
        if let Some(body) = body_mut(physics, hand.entity) {
            body.set_position(target, true);
            body.set_linvel(Vector::zeros(), true);
            body.set_angvel(Vector::zeros(), true);
        }
    }

    /// The nearest thing a closing hand may have, and whether it is a wall.
    fn nearest(
        &self,
        physics: &PhysicsSystem,
        world: &FlintWorld,
        tuning: &Tuning,
        i: usize,
    ) -> Option<(EntityId, bool)> {
        let hand = &self.hands[i];
        let reach = Reach::read(world, hand.entity, hand.side);
        // Both where the hand is and where the player's own is: one may be
        // kept from the other by the very thing it reaches for
        let at =
            [*body(physics, hand.entity)?.position(), hand.target].map(|pose| pose * reach.palm);
        let about: Shape = Ball::new(reach.reach).into();
        let point: Shape = Ball::new(0.001).into();
        let own: Vec<EntityId> = self.hands.iter().map(|h| h.entity).collect();
        let mut best: Option<(f32, EntityId, bool)> = None;
        for palm in at {
            let pose = Pose::from_parts(palm.into(), Rotation::identity());
            let mut met = Vec::new();
            physics.queries().intersections_with_shape(
                physics.colliders(),
                &pose,
                &about,
                QueryFilter::new(),
                |handle| {
                    met.push(handle);
                    true
                },
            );
            for handle in met {
                let Some(entity) = physics.entity_of_collider(handle) else {
                    continue;
                };
                if own.contains(&entity) {
                    continue;
                }
                let Some(collider) = physics.colliders().get(handle) else {
                    continue;
                };
                let dynamic = collider
                    .parent()
                    .and_then(|b| physics.bodies().get(b))
                    .is_some_and(|b| b.is_dynamic());
                let Some(wall) = may_have(world, tuning, entity, dynamic, collider.is_sensor())
                else {
                    continue;
                };
                let near = contact(
                    &pose,
                    &point,
                    collider.position(),
                    collider.shape(),
                    reach.reach,
                );
                // Inside it is as near as can be
                let distance = near.map_or(reach.reach, |c| c.dist.max(0.0));
                if best.is_none_or(|b| distance < b.0) {
                    best = Some((distance, entity, wall));
                }
            }
        }
        best.map(|b| (b.1, b.2))
    }

    /// Close a hand on what is nearest it.
    fn take(
        &mut self,
        physics: &mut PhysicsSystem,
        world: &FlintWorld,
        state: &mut VrState,
        tuning: &Tuning,
        i: usize,
    ) {
        let Some((entity, wall)) = self.nearest(physics, world, tuning, i) else {
            return;
        };
        let (side, own) = (self.hands[i].side, self.hands[i].entity);
        let Some(here) = body(physics, own).map(|b| *b.position()) else {
            return;
        };
        if wall {
            let Some(place) = place_of(physics, entity) else {
                return;
            };
            self.holds += 1;
            // Laid where the player's own hand is: the wall then takes the
            // player no way until that hand moves
            self.hands[i].has = Some(Has::Wall {
                entity,
                at: place.inverse() * self.hands[i].target,
                order: self.holds,
            });
            self.climbed.clear();
            self.happened.push(Happened::Climbing(side, entity));
        } else {
            let grip = Grip::read(world, entity);
            let other = self.hands.iter().position(|h| {
                h.entity != own
                    && matches!(&h.has, Some(Has::Thing { entity: e, .. }) if *e == entity)
            });
            // A second hand on a thing for one takes it from the first
            let second = match other {
                Some(first) if !grip.two_handed => {
                    self.release(physics, first);
                    false
                }
                other => other.is_some(),
            };
            let reach = Reach::read(world, own, side);
            let Some(thing) = body_mut(physics, entity) else {
                return;
            };
            let (at_hand, at_thing) = match grip.handle.filter(|_| !second) {
                Some(handle) => {
                    // It comes to the hand by its handle
                    let palm = Pose::from_parts(reach.palm.into(), Rotation::identity());
                    thing.set_position(here * palm * handle.inverse(), true);
                    (palm, handle)
                }
                None => (Pose::identity(), thing.position().inverse() * here),
            };
            let (Some(a), Some(b)) = (physics.body_of(own), physics.body_of(entity)) else {
                return;
            };
            let Some(hold) = physics.hold(a, at_hand, b, at_thing) else {
                return;
            };
            self.hands[i].has = Some(Has::Thing {
                entity,
                hold,
                grip,
                went: VecDeque::new(),
            });
            self.happened.push(Happened::Grabbed(side, entity));
        }
        state.buzz(Buzz {
            side,
            strength: 0.4,
            seconds: 0.03,
            hertz: 0.0,
        });
    }

    /// Open a hand. What it held goes on as it was going, unless the other
    /// still has it.
    fn release(&mut self, physics: &mut PhysicsSystem, i: usize) {
        let side = self.hands[i].side;
        match self.hands[i].has.take() {
            Some(Has::Thing {
                entity,
                hold,
                grip,
                went,
            }) => {
                physics.let_go(hold);
                let still = self
                    .hands
                    .iter()
                    .any(|h| matches!(&h.has, Some(Has::Thing { entity: e, .. }) if *e == entity));
                if !still && !went.is_empty() {
                    let (v, w) = thrown(&went);
                    if let Some(thing) = body_mut(physics, entity) {
                        thing.set_linvel(v * grip.throw, true);
                        thing.set_angvel(w * grip.throw, true);
                    }
                }
                let own = self.hands[i].entity;
                let both = physics.body_of(own).zip(physics.body_of(entity));
                let pass = both.and_then(|(a, b)| physics.pass(a, b));
                self.leaving.extend(pass.map(|p| (p, own, entity)));
                self.happened.push(Happened::Released(side, entity));
            }
            Some(Has::Wall { entity, .. }) => {
                self.happened.push(Happened::LetGo(side, entity));
            }
            None => {}
        }
    }

    /// The way a hand on a wall moves the player this step: the one that
    /// closed last.
    pub fn pull(&self, physics: &PhysicsSystem) -> Option<Vector<Real>> {
        let last = self
            .hands
            .iter()
            .filter_map(|h| match &h.has {
                Some(Has::Wall { entity, at, order }) => Some((*order, h, entity, at)),
                _ => None,
            })
            .max_by_key(|h| h.0)?;
        let (_, hand, entity, at) = last;
        let held = place_of(physics, *entity)? * at;
        Some(held.translation.vector - hand.target.translation.vector)
    }

    /// The player moved this fast by a hold. Once no hand has one, how fast
    /// they are thrown by it, once.
    pub fn flung(&mut self, pulled: bool, velocity: Vector<Real>) -> Option<Vector<Real>> {
        if pulled {
            if self.climbed.len() == THROW {
                self.climbed.pop_front();
            }
            self.climbed.push_back((velocity, Vector::zeros()));
            return None;
        }
        (!self.climbed.is_empty()).then(|| {
            let (v, _) = thrown(&self.climbed);
            self.climbed.clear();
            v
        })
    }

    /// Ask every hand, and what it holds, for the speed that brings it to
    /// the player's own by the step's end.
    pub fn drive(
        &mut self,
        physics: &mut PhysicsSystem,
        world: &FlintWorld,
        state: &mut VrState,
        dt: f32,
    ) {
        // How fast what is held really went, the last step
        for hand in &mut self.hands {
            if let Some(Has::Thing { entity, went, .. }) = &mut hand.has {
                if let Some(b) = body(physics, *entity) {
                    if went.len() == THROW {
                        went.pop_front();
                    }
                    went.push_back((*b.linvel(), *b.angvel()));
                }
            }
        }
        self.leaving.retain(|&(pass, hand, thing)| {
            let near = physics.holds(pass) && !clear(physics, hand, thing);
            if !near {
                physics.let_go(pass);
            }
            near
        });
        let mut done: Vec<EntityId> = Vec::new();
        for i in 0..self.hands.len() {
            // The player may have moved since the hand closed
            self.aim(world, state, i);
            if let Some(Has::Wall { entity, at, .. }) = &self.hands[i].has {
                if let Some(place) = place_of(physics, *entity) {
                    self.hands[i].target = place * at;
                }
            }
        }
        for i in 0..self.hands.len() {
            let hand = &self.hands[i];
            if done.contains(&hand.entity) {
                continue;
            }
            let Some(own) = body(physics, hand.entity) else {
                continue;
            };
            let off = (hand.target.translation.vector - own.translation()).norm();
            let thing = match &hand.has {
                Some(Has::Thing { entity, grip, .. }) => Some((*entity, grip.breaks)),
                _ => None,
            };
            match thing {
                Some((_, breaks)) if off > breaks => {
                    self.release(physics, i);
                    continue;
                }
                None if off > LOST => {
                    self.put(physics, i);
                    continue;
                }
                _ => {}
            }
            let other = thing.and_then(|(entity, _)| {
                self.hands.iter().position(|h| {
                    h.entity != hand.entity
                        && matches!(&h.has, Some(Has::Thing { entity: e, .. }) if *e == entity)
                })
            });
            let hands: Vec<usize> = std::iter::once(i).chain(other).collect();
            done.extend(hands.iter().map(|&h| self.hands[h].entity));
            self.drive_group(physics, world, &hands, thing.map(|t| t.0), dt);
        }
        self.feel(physics, state);
    }

    /// The hands in `hands` and the `thing` they hold, as one rigid body.
    fn drive_group(
        &self,
        physics: &mut PhysicsSystem,
        world: &FlintWorld,
        hands: &[usize],
        thing: Option<EntityId>,
        dt: f32,
    ) {
        let mut force = 0.0;
        let mut torque = 0.0;
        let mut at = Vec::new();
        for &i in hands {
            let hand = &self.hands[i];
            let reach = Reach::read(world, hand.entity, hand.side);
            force += reach.force;
            torque += reach.torque;
            let Some(b) = body(physics, hand.entity) else {
                return;
            };
            at.push((*b.position(), hand.target));
        }
        let handles: Vec<RigidBodyHandle> = hands
            .iter()
            .map(|&i| self.hands[i].entity)
            .chain(thing)
            .filter_map(|e| physics.body_of(e))
            .collect();
        let middle = |of: fn(&(Pose, Pose)) -> &Pose| {
            at.iter()
                .map(|p| of(p).translation.vector)
                .sum::<Vector<Real>>()
                / at.len() as f32
        };
        let (pivot, goal) = (middle(|p| &p.0), middle(|p| &p.1));
        // One hand turns what it holds as it is turned. Two turn it by the
        // line between them, and about that line as both are turned
        let turn = match &at[..] {
            [(now, want)] => (want.rotation * now.rotation.inverse()).scaled_axis(),
            [(a, a_want), (b, b_want), ..] => {
                let line = b.translation.vector - a.translation.vector;
                let want = b_want.translation.vector - a_want.translation.vector;
                let swing = Rotation::rotation_between(&line, &want);
                match (swing, line.try_normalize(1e-3)) {
                    (Some(swing), Some(axis)) => {
                        let about = |now: &Pose, want: &Pose| {
                            (want.rotation * now.rotation.inverse())
                                .scaled_axis()
                                .dot(&axis)
                        };
                        let roll = (about(a, a_want) + about(b, b_want)) / 2.0;
                        swing.scaled_axis() + axis * roll
                    }
                    // Both in one place: there is no line
                    _ => (a_want.rotation * a.rotation.inverse()).scaled_axis(),
                }
            }
            [] => return,
        };

        let mut mass = 0.0;
        let mut momentum = Vector::zeros();
        let mut parts = Vec::new();
        for &handle in &handles {
            let Some(b) = physics.bodies().get(handle) else {
                continue;
            };
            mass += b.mass();
            momentum += b.velocity_at_point(&Point::from(pivot)) * b.mass();
            parts.push((handle, b.center_of_mass().coords - pivot, b.mass()));
        }
        if mass <= 0.0 {
            return;
        }
        let spin_now = {
            let n = handles.len().max(1) as f32;
            let sum: Vector<Real> = handles
                .iter()
                .filter_map(|&h| physics.bodies().get(h))
                .map(|b| *b.angvel())
                .sum();
            sum / n
        };
        // How hard it is to turn about the hand
        let mut inertia = nalgebra::Matrix3::zeros();
        for &(handle, arm, m) in &parts {
            if let Some(b) = physics.bodies().get(handle) {
                let own = b.world_inv_inertia().try_inverse();
                inertia += own.unwrap_or_else(nalgebra::Matrix3::zeros);
            }
            let skew = nalgebra::Matrix3::new(
                0.0, -arm.z, arm.y, //
                arm.z, 0.0, -arm.x, //
                -arm.y, arm.x, 0.0,
            );
            inertia -= skew * skew * m;
        }
        let limit = |v: Vector<Real>, most: f32| match v.norm() {
            n if n > most => v * (most / n.max(1e-9)),
            _ => v,
        };
        // Its weight is carried before anything is moved by what is left
        let weight = physics.gravity()
            * parts
                .iter()
                .filter_map(|p| physics.bodies().get(p.0))
                .map(|b| b.mass() * b.gravity_scale())
                .sum::<f32>();
        let speed = (goal - pivot) / dt;
        let push = limit((speed - momentum / mass) * mass - weight * dt, force * dt) / mass;
        let asked = turn / dt - spin_now;
        let twist = inertia * asked;
        let share = (torque * dt / twist.norm().max(1e-9)).min(1.0);
        let spin = asked * share;
        for (handle, arm, _) in parts {
            if let Some(b) = physics
                .bodies_mut()
                .get_mut(handle)
                .filter(|b| b.is_dynamic())
            {
                let v = b.linvel() + push + spin.cross(&arm);
                let w = b.angvel() + spin;
                b.set_linvel(v, true);
                b.set_angvel(w, true);
            }
        }
    }

    /// A hand that meets something is felt.
    fn feel(&mut self, physics: &PhysicsSystem, state: &mut VrState) {
        for hand in &mut self.hands {
            let hardest = physics
                .contacts_of(hand.entity)
                .iter()
                .map(|c| c.contact.impulse)
                .fold(0.0, f32::max);
            let touching = hardest > 0.0;
            if touching && !hand.touching {
                state.buzz(Buzz {
                    side: hand.side,
                    strength: (hardest * 0.5).clamp(0.05, 0.7),
                    seconds: 0.02,
                    hertz: 0.0,
                });
            }
            hand.touching = touching;
        }
    }

    /// Scene and run are over, or the player has no hands now.
    pub fn let_all_go(&mut self, physics: &mut PhysicsSystem) {
        for i in 0..self.hands.len() {
            self.release(physics, i);
        }
        for (pass, ..) in self.leaving.drain(..) {
            physics.let_go(pass);
        }
    }
}

/// Whether a hand may have this, and whether it is a wall to it.
fn may_have(
    world: &FlintWorld,
    tuning: &Tuning,
    entity: EntityId,
    dynamic: bool,
    sensor: bool,
) -> Option<bool> {
    let says = |component: &str| {
        let v = world.view(entity, component);
        v.exists().then(|| v.bool("enabled", true))
    };
    // What the thing says of itself goes before what the rig says of all
    if dynamic {
        let grab = says(VR_GRAB).unwrap_or(tuning.grabs == Takes::Any && !sensor);
        if grab && tuning.grabs != Takes::None {
            return Some(false);
        }
    }
    let climb = says(VR_CLIMB).unwrap_or(tuning.climbs == Takes::Any && !dynamic && !sensor);
    (climb && tuning.climbs != Takes::None).then_some(true)
}

/// Write the player's feet and the way they face as the rig's transform.
pub fn write_rig(world: &mut FlintWorld, rig: EntityId, feet: Vector<Real>, state: &VrState) {
    let yaw = yaw_of(&state.head_in_world().pose.rotation).to_degrees();
    let array = |v: [f32; 3]| Value::Array(v.iter().map(|c| Value::Float(*c as f64)).collect());
    if let Some(mut c) = world.get_components_mut(rig) {
        c.set_field(TRANSFORM, "position", array([feet.x, feet.y, feet.z]));
        c.set_field(TRANSFORM, "rotation", array([0.0, yaw, 0.0]));
    }
}
