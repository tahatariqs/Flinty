//! The step: what changed carried into Box3D's world, the simulation moved
//! on, and what it did read back.
//!
//! Nothing outside a step touches Box3D. A body, collider or joint that is
//! made, changed or removed is listed by its set, and [`Solver::flush`]
//! brings Box3D up to all of them: as a step begins, or before it when a
//! question is asked of what is new ([`crate::world::PhysicsWorld`]'s
//! `catch_up_queries`). What costs is what changed and what is awake.

use super::arena::Index;
use super::beside::make_room;
use super::body::{
    changed as body_changed, RigidBody, RigidBodyHandle, RigidBodySet, RigidBodyType,
};
use super::collider::{
    changed as collider_changed, Collider, ColliderHandle, ColliderSet, CombineRule,
};
use super::convert::{b_aabb, b_matrix, b_point, b_pose, b_quat, b_vec, point_of, pose_of, vec_of};
use super::distance;
use super::joint::JointSet;
use super::math::{Isometry, Matrix, Point, Real, Vector};
use super::query::Queries;
use super::shape::Shape;
use box3d_rust::body::{
    body_allow_fast_rotation, body_apply_mass_from_shapes, body_disable, body_enable,
    body_enable_sleep, body_is_awake, body_is_sleep_enabled, body_is_valid,
    body_set_angular_damping, body_set_angular_velocity, body_set_awake, body_set_bullet,
    body_set_gravity_scale, body_set_linear_damping, body_set_linear_velocity, body_set_mass_data,
    body_set_motion_locks, body_set_transform, body_set_type, create_body, destroy_body,
    get_body_sim,
};
use box3d_rust::contact::contact_flags;
use box3d_rust::core::NULL_INDEX;
use box3d_rust::geometry::SurfaceMaterial;
use box3d_rust::geometry::{Capsule as BCapsule, MassData, Sphere};
use box3d_rust::id::{BodyId, ContactId, ShapeId, NULL_BODY_ID, NULL_SHAPE_ID};
use box3d_rust::joint::{destroy_joint, joint_is_valid};
use box3d_rust::math_functions::{transform_point, VEC3_ONE, VEC3_ZERO};
use box3d_rust::shape::{
    create_capsule_shape, create_hull_shape, create_shared_height_field_shape,
    create_shared_mesh_shape, create_sphere_shape, destroy_shape, shape_is_valid, shape_set_filter,
    shape_set_surface_material,
};
use box3d_rust::solver_set::AWAKE_SET;
use box3d_rust::types::{
    default_body_def, default_shape_def, default_world_def, BodyType, Filter, MotionLocks,
};
#[cfg(test)]
use box3d_rust::world::world_get_awake_body_count;
use box3d_rust::world::{
    world_get_body_events, world_get_contact_events, world_set_gravity, World,
};
use flint_runtime::Contact;
use std::collections::{HashMap, HashSet};

/// A collider's layers are the low 32 bits of its shape's category, and a
/// sensor's the high ones, which no mask of a solid has: Box3D never makes a
/// contact with a sensor, and a question can leave them all out.
pub(crate) const SENSOR_SHIFT: u32 = 32;
/// Box3D's own default: the contacts and joints are solved this many times a
/// step, each over its share of it.
const SUB_STEPS: i32 = 4;
/// The fastest anything moves, m/s. What a kinematic body is asked to cover
/// faster than this it is put at.
const FASTEST: Real = 4_000.0;
/// A landing slower than this, m/s, doesn't bounce: twice what gravity adds
/// in a step, so what rests stays at rest.
const BOUNCES_FROM: Real = 0.35;
/// Box3D makes a contact 2 cm before two shapes meet. Closer than this they
/// have.
const MET: Real = 1.0e-3;
/// Inertia about an axis a body may not turn on, in times the free one's.
const LOCKED: Real = 1.0e4;
/// How far a kinematic body may end up from where it was sent before it is
/// put there: metres, and the sine of half an angle.
const ASTRAY: Real = 1.0e-5;

/// Something a step began or ended.
#[derive(Clone, Copy, Debug)]
pub(crate) enum CollisionEvent {
    /// Two colliders met: where, the normal from the first to the second,
    /// and how hard.
    Started(ColliderHandle, ColliderHandle, Option<Contact>),
    Stopped(ColliderHandle, ColliderHandle),
    /// A collider came into a sensor, which is the first.
    Entered(ColliderHandle, ColliderHandle),
    Left(ColliderHandle, ColliderHandle),
}

/// Two colliders Box3D holds a contact for.
#[derive(Clone, Copy, Debug)]
struct Touch {
    a: ColliderHandle,
    b: ColliderHandle,
    /// They have met, and that was told
    met: bool,
}

impl Touch {
    fn pair(&self) -> (ColliderHandle, ColliderHandle) {
        (self.a.min(self.b), self.a.max(self.b))
    }
}

type ContactKey = (i32, u32);

fn key(id: ContactId) -> ContactKey {
    (id.index1 - 1, id.generation)
}

pub(crate) struct Solver {
    /// The steps taken, which a body tells the last one that moved it by
    steps: u32,
    world: World,
    /// Kinematic bodies with a pose to be at by the end of the next step
    sent: Vec<RigidBodyHandle>,
    /// And those the last step moved
    moving: HashSet<RigidBodyHandle>,
    touches: HashMap<ContactKey, Touch>,
    /// The contacts of `touches` that haven't met
    nearing: Vec<ContactKey>,
    sensors: HashSet<ColliderHandle>,
    /// Each sensor and what is in it, in order
    inside: Vec<(ColliderHandle, ColliderHandle)>,
    /// Colliders made or changed since the last step, for the sensors
    stirred: HashSet<ColliderHandle>,
}

fn friction(a: f32, rules_a: u64, b: f32, rules_b: u64) -> f32 {
    CombineRule::from_bits(rules_a).combine(CombineRule::from_bits(rules_b), a, b)
}

fn restitution(a: f32, rules_a: u64, b: f32, rules_b: u64) -> f32 {
    CombineRule::from_bits(rules_a >> 2).combine(CombineRule::from_bits(rules_b >> 2), a, b)
}

/// The collider a Box3D shape is of.
pub(crate) fn handle_of(world: &World, shape: i32) -> ColliderHandle {
    ColliderHandle(Index::from_bits(world.shapes[shape as usize].user_data))
}

fn index_of(id: BodyId) -> i32 {
    id.index1 - 1
}

fn finite(pose: &Isometry<Real>) -> bool {
    pose.translation.vector.iter().all(|c| c.is_finite())
        && pose.rotation.coords.iter().all(|c| c.is_finite())
}

impl Solver {
    pub fn new(gravity: &Vector<Real>) -> Self {
        let mut def = default_world_def();
        def.gravity = b_vec(gravity);
        def.restitution_threshold = BOUNCES_FROM;
        def.maximum_linear_speed = FASTEST;
        def.friction_callback = Some(friction);
        def.restitution_callback = Some(restitution);
        Self {
            steps: 0,
            world: World::new(&def),
            sent: Vec::new(),
            moving: HashSet::new(),
            touches: HashMap::new(),
            nearing: Vec::new(),
            sensors: HashSet::new(),
            inside: Vec::new(),
            stirred: HashSet::new(),
        }
    }

    pub fn queries(&self) -> Queries<'_> {
        Queries::of(&self.world)
    }

    /// How many pairs of shapes are near each other, touching or not.
    #[cfg(test)]
    pub fn pair_count(&self) -> usize {
        self.world.contact_id_pool.id_count() as usize
    }

    /// How many bodies the last step left awake.
    #[cfg(test)]
    pub fn awake_count(&self) -> usize {
        world_get_awake_body_count(&self.world) as usize
    }

    // ------------------------------------------------------------------
    // Into Box3D
    // ------------------------------------------------------------------

    /// Carry everything changed since the last time into Box3D's world.
    /// Returns whether there was anything.
    pub fn flush(
        &mut self,
        bodies: &mut RigidBodySet,
        colliders: &mut ColliderSet,
        joints: &mut JointSet,
    ) -> bool {
        let world = &mut self.world;
        let mut any = false;

        for id in joints.take_gone() {
            any = true;
            if joint_is_valid(world, id) {
                destroy_joint(world, id, true);
            }
        }
        for (_, shape, host) in std::mem::take(&mut colliders.gone) {
            any = true;
            unmake(world, shape, host);
        }
        for id in std::mem::take(&mut bodies.gone) {
            any = true;
            if body_is_valid(world, id) {
                destroy_body(world, id);
            }
        }

        // Where each body is and how it moves, before the shapes on it and
        // the mass they give it
        let changed = bodies.take_changed();
        any |= !changed.is_empty();
        let mut rest = Vec::with_capacity(changed.len());
        make_bodies_room(world, bodies, &changed);
        for handle in changed {
            let Some(body) = bodies.get_told(handle) else {
                continue;
            };
            let mut changes = std::mem::take(&mut body.changes);
            if body.id == NULL_BODY_ID {
                body.id = make_body(world, handle, body);
                if body.id == NULL_BODY_ID {
                    tracing::warn!(
                        "physics: a body made nowhere (its pose is {:?}) is left out",
                        body.position()
                    );
                    continue;
                }
                changes = (changes | body_changed::MASS)
                    & !(body_changed::POSE | body_changed::TYPE | body_changed::TUNING);
            }
            if changes & body_changed::TYPE != 0 {
                body_set_type(world, body.id, type_of(body.body_type()));
                changes |= body_changed::MASS | body_changed::TUNING | body_changed::VELOCITY;
            }
            if changes & body_changed::TUNING != 0 {
                tune(world, body);
                changes |= body_changed::MASS;
            }
            if changes & body_changed::POSE != 0 {
                place(world, body, colliders, &mut self.stirred);
            }
            if changes & body_changed::ENABLED != 0 {
                if body.is_enabled() {
                    body_enable(world, body.id);
                } else {
                    body_disable(world, body.id);
                }
                changes |= body_changed::MASS | body_changed::VELOCITY;
                for &c in body.colliders() {
                    if let Some(c) = colliders.get(c).filter(|c| c.host != NULL_BODY_ID) {
                        if body.is_enabled() {
                            body_enable(world, c.host);
                        } else {
                            body_disable(world, c.host);
                        }
                    }
                }
                self.stirred.extend(body.colliders());
            }
            if changes & body_changed::TARGET != 0 {
                self.sent.push(handle);
            }
            rest.push((handle, changes));
        }

        for handle in colliders.take_changed() {
            any = true;
            let Some(collider) = colliders.get_told(handle) else {
                continue;
            };
            let changes = std::mem::take(&mut collider.changes);
            if changes == 0 {
                continue;
            }
            let Some(body) = collider.parent().and_then(|b| bodies.get_told(b)) else {
                continue;
            };
            self.stirred.insert(handle);
            if collider.is_sensor() {
                self.sensors.insert(handle);
            } else {
                self.sensors.remove(&handle);
            }
            if changes & collider_changed::SHAPE != 0 {
                collider.follow(body.position());
                unmake(world, collider.id, collider.host);
                collider.id = NULL_SHAPE_ID;
                collider.host = NULL_BODY_ID;
                if body.id != NULL_BODY_ID {
                    make_shape(world, handle, collider, body);
                }
            } else if collider.id != NULL_SHAPE_ID {
                if changes & collider_changed::SURFACE != 0 {
                    shape_set_surface_material(world, collider.id, surface(collider));
                    look_again(world, collider.id);
                }
                if changes & collider_changed::FILTER != 0 {
                    shape_set_filter(world, collider.id, filter(collider), true);
                }
            }
            if changes & (collider_changed::SHAPE | collider_changed::MASS) != 0 {
                let handle = collider.parent().expect("it has one");
                rest.push((handle, body_changed::MASS));
            }
        }

        rest.sort_unstable_by_key(|(handle, _)| *handle);
        rest.dedup_by(|(next, more), (last, changes)| {
            let same = next == last;
            if same {
                *changes |= *more;
            }
            same
        });
        for (handle, changes) in rest {
            if changes & body_changed::MASS != 0 {
                if let Some(body) = bodies.get_told(handle) {
                    body.recompute_mass_properties_from_colliders(colliders);
                    body.changes &= !body_changed::MASS;
                }
            }
            let Some(body) = bodies.get(handle).filter(|b| b.id != NULL_BODY_ID) else {
                continue;
            };
            if changes & body_changed::MASS != 0 {
                weigh(world, body);
            }
            if !body.is_enabled() {
                continue;
            }
            // (A new mass's centre moves what Box3D calls its velocity)
            let speeds = body_changed::VELOCITY | body_changed::MASS;
            if changes & speeds != 0 && !body.is_fixed() && !body.sleeping {
                let (v, w) = (body.linvel(), body.angvel());
                if v.iter().chain(w.iter()).all(|c| c.is_finite()) {
                    body_set_linear_velocity(world, body.id, b_vec(v));
                    body_set_angular_velocity(world, body.id, b_vec(w));
                }
            }
            if changes & body_changed::WAKE != 0 {
                body_set_awake(world, body.id, true);
            } else if changes & body_changed::SLEEP != 0
                && body.sleeping
                && !body.is_fixed()
                && body_is_awake(world, body.id)
            {
                body_set_awake(world, body.id, false);
            }
        }

        joints.carry(world, bodies);
        any
    }

    // ------------------------------------------------------------------
    // The step
    // ------------------------------------------------------------------

    /// Simulate `dt` seconds, and say what met and what parted.
    pub fn step(
        &mut self,
        dt: Real,
        gravity: &Vector<Real>,
        bodies: &mut RigidBodySet,
        colliders: &mut ColliderSet,
        joints: &mut JointSet,
    ) -> Vec<CollisionEvent> {
        self.steps = self.steps.wrapping_add(1).max(1);
        self.flush(bodies, colliders, joints);
        world_set_gravity(&mut self.world, b_vec(gravity));
        self.send_kinematic(dt, bodies);
        self.world.step(dt, SUB_STEPS);
        self.read_bodies(bodies, colliders);
        let mut events = Vec::new();
        self.read_contacts(&mut events);
        self.read_sensors(bodies, colliders, &mut events);
        events
    }

    /// The last step's number, which [`RigidBody::before`] asks for.
    pub fn steps(&self) -> u32 {
        self.steps
    }

    /// Set each kinematic body off for the pose it was given, at the speed
    /// that has it there as the step ends, and stop those given none.
    fn send_kinematic(&mut self, dt: Real, bodies: &mut RigidBodySet) {
        let world = &mut self.world;
        let mut moving = HashSet::new();
        for handle in std::mem::take(&mut self.sent) {
            let Some(body) = bodies.get_told(handle) else {
                continue;
            };
            let target = *body.next_position();
            let at = body.id;
            if body.body_type() != RigidBodyType::KinematicPositionBased
                || at == NULL_BODY_ID
                || !body.is_enabled()
                || !finite(&target)
                || dt <= 0.0
            {
                continue;
            }
            let sim = get_body_sim(world, index_of(at));
            let from = pose_of(sim.transform);
            let centre = target * point_of(sim.local_center);
            let v = (centre - point_of(sim.center)) / dt;
            let w = (target.rotation * from.rotation.inverse()).scaled_axis() / dt;
            if v == Vector::zeros() && w == Vector::zeros() {
                continue;
            }
            if v.norm() > FASTEST * 0.9 {
                // Too far to go: it is there, and nothing is dragged along
                body_set_transform(
                    world,
                    at,
                    b_vec(&target.translation.vector),
                    b_quat(&target.rotation),
                );
                let still = Vector::zeros();
                body.moved(self.steps, target, still, still);
                wake_around(world, at);
                continue;
            }
            body_set_linear_velocity(world, at, b_vec(&v));
            body_set_angular_velocity(world, at, b_vec(&w));
            body.moved_at(v, w);
            moving.insert(handle);
        }
        for handle in self.moving.difference(&moving) {
            if let Some(body) = bodies.get_told(*handle).filter(|b| b.is_kinematic()) {
                let still = Vector::zeros();
                body.moved_at(still, still);
                if body.id != NULL_BODY_ID && body.is_enabled() {
                    body_set_linear_velocity(world, body.id, VEC3_ZERO);
                    body_set_angular_velocity(world, body.id, VEC3_ZERO);
                }
            }
        }
        // Box3D lets what rests on a body that moves slowly, or hangs from
        // one, fall asleep and be left behind
        for handle in &moving {
            if let Some(body) = bodies.get(*handle) {
                wake_around(world, body.id);
            }
        }
        self.moving = moving;
    }

    /// Where the step left every body that moved.
    fn read_bodies(&mut self, bodies: &mut RigidBodySet, colliders: &mut ColliderSet) {
        let sensing = !self.sensors.is_empty();
        let mut astray = Vec::new();
        for event in world_get_body_events(&self.world) {
            let handle = RigidBodyHandle(Index::from_bits(event.user_data));
            let Some(body) = bodies.get_told(handle) else {
                continue;
            };
            let mut pose = pose_of(event.transform);
            if body.is_kinematic() {
                if body.body_type() == RigidBodyType::KinematicPositionBased {
                    if !self.moving.contains(&handle) {
                        continue;
                    }
                    let target = *body.next_position();
                    let turned = (target.rotation.inverse() * pose.rotation).imag().norm();
                    let off = (target.translation.vector - pose.translation.vector).norm();
                    if off > ASTRAY || turned > ASTRAY {
                        astray.push((body.id, target));
                    }
                    pose = target;
                }
                let (v, w) = (*body.linvel(), *body.angvel());
                body.moved(self.steps, pose, v, w);
            } else {
                let at = &self.world.bodies[index_of(event.body_id) as usize];
                let (v, w) = if at.set_index == AWAKE_SET {
                    let set = &self.world.solver_sets[AWAKE_SET as usize];
                    let state = &set.body_states[at.local_index as usize];
                    (
                        vec_of(state.linear_velocity),
                        vec_of(state.angular_velocity),
                    )
                } else {
                    (Vector::zeros(), Vector::zeros())
                };
                body.moved(self.steps, pose, v, w);
                body.sleeping = event.fell_asleep;
            }
            for &c in body.colliders() {
                if let Some(c) = colliders.get_told(c) {
                    c.follow(&pose);
                }
                if sensing {
                    self.stirred.insert(c);
                }
            }
        }
        for (id, pose) in astray {
            let (p, q) = (b_vec(&pose.translation.vector), b_quat(&pose.rotation));
            body_set_transform(&mut self.world, id, p, q);
        }
    }

    // ------------------------------------------------------------------
    // Contacts
    // ------------------------------------------------------------------

    fn read_contacts(&mut self, events: &mut Vec<CollisionEvent>) {
        let told = world_get_contact_events(&self.world);
        // A contact that ended. One whose shapes were made again in place
        // comes back in the same step under another name, and goes on
        let mut ended: Vec<Touch> = Vec::new();
        for event in told.end_events {
            ended.extend(self.touches.remove(&key(event.contact_id)));
        }
        let mut again: HashMap<_, usize> = HashMap::new();
        if !told.begin_events.is_empty() {
            again.extend(ended.iter().enumerate().map(|(i, t)| (t.pair(), i)));
        }
        for event in told.begin_events {
            let key = key(event.contact_id);
            let mut touch = Touch {
                a: handle_of(&self.world, event.shape_id_a.index1 - 1),
                b: handle_of(&self.world, event.shape_id_b.index1 - 1),
                met: false,
            };
            if let Some(i) = again.remove(&touch.pair()) {
                touch.met = std::mem::take(&mut ended[i].met);
            }
            if !touch.met {
                self.nearing.push(key);
            }
            self.touches.insert(key, touch);
        }
        for t in ended.iter().filter(|t| t.met) {
            events.push(CollisionEvent::Stopped(t.a, t.b));
        }

        let (world, touches) = (&self.world, &mut self.touches);
        self.nearing.retain(|key| {
            let Some(touch) = touches.get_mut(key) else {
                return false;
            };
            if !has_met(world, key.0) {
                return true;
            }
            touch.met = true;
            let contact = measure(world, key.0, true);
            events.push(CollisionEvent::Started(touch.a, touch.b, contact));
            false
        });
    }

    /// Everything `collider` is touching as of the last step, each with the
    /// contact from `collider`'s side.
    pub fn touching(
        &self,
        colliders: &ColliderSet,
        collider: ColliderHandle,
    ) -> Vec<(ColliderHandle, Contact)> {
        let mut out = Vec::new();
        let world = &self.world;
        let Some(c) = colliders
            .get(collider)
            .filter(|c| shape_is_valid(world, c.id))
        else {
            return out;
        };
        let shape = c.id.index1 - 1;
        contacts_on(world, world.shapes[shape as usize].body_id, |at| {
            let contact = &world.contacts[at as usize];
            let first = contact.shape_id_a == shape;
            if !first && contact.shape_id_b != shape {
                return;
            }
            let met = self.touches.get(&(at, contact.generation));
            if let Some(touch) = met.filter(|t| t.met) {
                let other = if first { touch.b } else { touch.a };
                out.extend(measure(world, at, first).map(|m| (other, m)));
            }
        });
        out
    }

    /// Give `visit` every contact that has met: its two colliders, and each
    /// point of it, with the normal from the first and its impulse, N s.
    pub fn each_contact_point(
        &self,
        mut visit: impl FnMut(ColliderHandle, ColliderHandle, Point<Real>, Vector<Real>, Real),
    ) {
        let mut met: Vec<(&ContactKey, &Touch)> =
            self.touches.iter().filter(|(_, t)| t.met).collect();
        met.sort_unstable_by_key(|(key, _)| **key);
        for (key, touch) in met {
            let base = anchored_at(&self.world, key.0);
            for m in &self.world.contacts[key.0 as usize].manifolds {
                for p in &m.points[..m.point_count as usize] {
                    let at = base.at(p);
                    visit(
                        touch.a,
                        touch.b,
                        at,
                        vec_of(m.normal),
                        p.total_normal_impulse,
                    );
                }
            }
        }
    }

    // ------------------------------------------------------------------
    // Sensors
    // ------------------------------------------------------------------

    /// What came into each sensor and what left it. Only what moved or
    /// changed is asked about: of two at rest nothing is new.
    fn read_sensors(
        &mut self,
        bodies: &RigidBodySet,
        colliders: &ColliderSet,
        events: &mut Vec<CollisionEvent>,
    ) {
        let stirred = std::mem::take(&mut self.stirred);
        self.sensors.retain(|h| colliders.contains(*h));
        if self.sensors.is_empty() && self.inside.is_empty() {
            return;
        }
        let mut now = Vec::new();
        for &handle in &stirred {
            if let Some(c) = colliders.get(handle) {
                self.meet(handle, c, bodies, colliders, &mut now);
            }
        }
        // Each pair found from both its ends, if both stirred
        now.sort_unstable();
        now.dedup();
        let mut inside = Vec::with_capacity(self.inside.len() + now.len());
        for &pair in &self.inside {
            let (sensor, other) = pair;
            let gone = !colliders.contains(sensor) || !colliders.contains(other);
            if !gone && !stirred.contains(&sensor) && !stirred.contains(&other) {
                inside.push(pair);
            } else if now.binary_search(&pair).is_err() {
                events.push(CollisionEvent::Left(sensor, other));
            }
        }
        for &pair in &now {
            if self.inside.binary_search(&pair).is_err() {
                events.push(CollisionEvent::Entered(pair.0, pair.1));
            }
        }
        inside.extend(now);
        inside.sort_unstable();
        self.inside = inside;
    }

    /// Each pair of a sensor and something in it that `handle` is one of:
    /// one of the two bodies is moved by the simulation.
    fn meet(
        &self,
        handle: ColliderHandle,
        c: &Collider,
        bodies: &RigidBodySet,
        colliders: &ColliderSet,
        found: &mut Vec<(ColliderHandle, ColliderHandle)>,
    ) {
        let enabled = |c: &Collider| {
            let body = c.parent().and_then(|b| bodies.get(b));
            body.filter(|b| b.is_enabled())
        };
        let Some(body) = enabled(c) else {
            return;
        };
        let sensors = (u32::MAX as u64) << SENSOR_SHIFT;
        let mask = if c.is_sensor() { u64::MAX } else { sensors };
        let trees = &self.world.broad_phase.trees;
        let trees = if body.is_dynamic() {
            &trees[..]
        } else {
            &trees[BodyType::Dynamic as usize..][..1]
        };
        let bounds = c.compute_aabb();
        let bounds = b_aabb(&bounds.mins, &bounds.maxs);
        for tree in trees {
            tree.query(bounds, mask, false, |_, shape| {
                let at = handle_of(&self.world, shape as i32);
                let Some(other) = colliders.get(at) else {
                    return true;
                };
                let apart = at == handle
                    || other.parent() == c.parent()
                    || !c.collision_groups().test(other.collision_groups())
                    || enabled(other).is_none()
                    || !distance::overlap(c.shape(), c.position(), other.shape(), other.position());
                if !apart {
                    // (Of two sensors, the one made first)
                    let theirs = other.is_sensor() && (!c.is_sensor() || at < handle);
                    found.push(if theirs { (at, handle) } else { (handle, at) });
                }
                true
            });
        }
    }
}

// ----------------------------------------------------------------------
// Bodies
// ----------------------------------------------------------------------

fn type_of(kind: RigidBodyType) -> BodyType {
    match kind {
        RigidBodyType::Dynamic => BodyType::Dynamic,
        RigidBodyType::Fixed => BodyType::Static,
        _ => BodyType::Kinematic,
    }
}

fn locks(body: &RigidBody) -> MotionLocks {
    // What stands still or goes where it is told turns as it is told
    let [x, y, z] = body.enabled_rotations();
    let held = body.is_dynamic();
    MotionLocks {
        angular_x: held && !x,
        angular_y: held && !y,
        angular_z: held && !z,
        ..Default::default()
    }
}

/// Room for the bodies among `changed` that Box3D hasn't yet, and a shape each.
fn make_bodies_room(world: &mut World, bodies: &RigidBodySet, changed: &[RigidBodyHandle]) {
    let new = changed.iter().filter_map(|h| bodies.get(*h));
    let new = new.filter(|b| b.id == NULL_BODY_ID);
    let (mut all, mut moving) = (0, 0);
    for body in new {
        all += 1;
        moving += usize::from(body.body_type() != RigidBodyType::Fixed);
    }
    make_room(&mut world.bodies, all);
    make_room(&mut world.shapes, all);
    make_room(&mut world.fat_aabbs, all);
    let awake = &mut world.solver_sets[AWAKE_SET as usize];
    make_room(&mut awake.body_sims, moving);
    make_room(&mut awake.body_states, moving);
}

fn make_body(world: &mut World, handle: RigidBodyHandle, body: &RigidBody) -> BodyId {
    let pose = body.position();
    if !finite(pose) {
        return NULL_BODY_ID;
    }
    let mut def = default_body_def();
    def.type_ = type_of(body.body_type());
    def.position = b_vec(&pose.translation.vector);
    def.rotation = b_quat(&pose.rotation);
    def.linear_damping = body.linear_damping().max(0.0);
    def.angular_damping = body.angular_damping().max(0.0);
    def.gravity_scale = body.gravity_scale();
    def.is_bullet = body.swept();
    def.enable_sleep = body.may_sleep();
    def.motion_locks = locks(body);
    // A wheel, a fan: nothing here is too fast to turn
    def.allow_fast_rotation = true;
    def.is_enabled = body.is_enabled();
    def.user_data = handle.0.to_bits();
    create_body(world, &def)
}

fn tune(world: &mut World, body: &RigidBody) {
    let id = body.id;
    body_set_linear_damping(world, id, body.linear_damping().max(0.0));
    body_set_angular_damping(world, id, body.angular_damping().max(0.0));
    body_set_gravity_scale(world, id, body.gravity_scale());
    body_set_bullet(world, id, body.swept());
    body_allow_fast_rotation(world, id, true);
    body_set_motion_locks(world, id, locks(body));
    if body_is_sleep_enabled(world, id) != body.may_sleep() {
        body_enable_sleep(world, id, body.may_sleep());
    }
}

/// Put a body at its pose at once.
fn place(
    world: &mut World,
    body: &RigidBody,
    colliders: &mut ColliderSet,
    stirred: &mut HashSet<ColliderHandle>,
) {
    let pose = body.position();
    if !finite(pose) {
        return;
    }
    let (p, q) = (b_vec(&pose.translation.vector), b_quat(&pose.rotation));
    body_set_transform(world, body.id, p, q);
    for &handle in body.colliders() {
        stirred.insert(handle);
        let Some(c) = colliders.get_told(handle) else {
            continue;
        };
        c.follow(pose);
        if let Some(at) = host_pose(c).filter(|_| c.host != NULL_BODY_ID) {
            let (p, q) = (b_vec(&at.translation.vector), b_quat(&at.rotation));
            body_set_transform(world, c.host, p, q);
            wake_around(world, c.host);
        }
    }
    wake_around(world, body.id);
}

/// Give a body its mass.
fn weigh(world: &mut World, body: &RigidBody) {
    if !body.is_dynamic() {
        // (Box3D wants to know how far a kinematic body reaches)
        return body_apply_mass_from_shapes(world, body.id);
    }
    let mass = body.mass_properties();
    let mut inertia = *mass.inertia();
    if let [(axis, _)] = body
        .enabled_rotations()
        .iter()
        .enumerate()
        .filter(|(_, free)| **free)
        .collect::<Vec<_>>()[..]
    {
        // One axis to turn on: a push off centre turns it about that one
        // alone. Box3D stops the other two, but only after a contact has
        // counted on them
        let mut free = Vector::zeros();
        free[axis] = 1.0;
        let free = body.rotation().inverse() * free;
        let about = free.dot(&(inertia * free));
        let along = free * free.transpose();
        inertia = along * about + (Matrix::identity() - along) * (about * LOCKED);
    }
    let usable = |v: &Real| v.is_finite();
    if !(mass.mass().is_finite() && mass.mass() >= 0.0 && inertia.iter().all(usable)) {
        return;
    }
    body_set_mass_data(
        world,
        body.id,
        MassData {
            mass: mass.mass(),
            center: b_point(&mass.local_com),
            inertia: b_matrix(&inertia),
        },
    );
}

/// Give `visit` each of a body's contacts.
fn contacts_on(world: &World, body: i32, mut visit: impl FnMut(i32)) {
    let mut next = world.bodies[body as usize].head_contact_key;
    while next != NULL_INDEX {
        let (contact, edge) = (next >> 1, (next & 1) as usize);
        next = world.contacts[contact as usize].edges[edge].next_key;
        visit(contact);
    }
}

/// Wake what rests on a body or is jointed to it, and keep it up.
fn wake_around(world: &mut World, id: BodyId) {
    let body = index_of(id);
    let mut others = Vec::new();
    contacts_on(world, body, |at| {
        let contact = &world.contacts[at as usize];
        if contact.flags & contact_flags::TOUCHING != 0 {
            others.extend(contact.edges.iter().map(|e| e.body_id));
        }
    });
    let mut next = world.bodies[body as usize].head_joint_key;
    while next != NULL_INDEX {
        let joint = &world.joints[(next >> 1) as usize];
        next = joint.edges[(next & 1) as usize].next_key;
        others.extend(joint.edges.iter().map(|e| e.body_id));
    }
    for other in others.into_iter().filter(|o| *o != body) {
        box3d_rust::body::wake_body_with_lock(world, other);
        world.bodies[other as usize].sleep_time = 0.0;
    }
}

// ----------------------------------------------------------------------
// Shapes
// ----------------------------------------------------------------------

fn surface(c: &Collider) -> SurfaceMaterial {
    SurfaceMaterial {
        friction: c.friction().max(0.0),
        restitution: c.restitution().max(0.0),
        user_material_id: c.friction_combine_rule() as u64
            | (c.restitution_combine_rule() as u64) << 2,
        ..default_shape_def().base_material
    }
}

fn filter(c: &Collider) -> Filter {
    let groups = c.collision_groups();
    let layers = groups.memberships.bits() as u64;
    let (category_bits, mask_bits) = if c.is_sensor() {
        (layers << SENSOR_SHIFT, 0)
    } else {
        (layers, groups.filter.bits() as u64)
    };
    Filter {
        category_bits,
        mask_bits,
        group_index: 0,
    }
}

/// Where a heightfield's own body stands.
fn host_pose(c: &Collider) -> Option<Isometry<Real>> {
    let field = c.shape().as_heightfield()?;
    Some(c.position() * field.host_pose())
}

fn make_shape(world: &mut World, handle: ColliderHandle, c: &mut Collider, body: &RigidBody) {
    let mut def = default_shape_def();
    def.base_material = surface(c);
    def.filter = filter(c);
    def.density = 0.0;
    def.update_body_mass = false;
    def.enable_contact_events = true;
    // What is under a body already there holds it at once
    def.invoke_contact_creation = true;
    def.user_data = handle.0.to_bits();

    /// Smaller than this is nothing to Box3D.
    const SMALLEST: Real = 1.0e-3;
    let place = c.position_wrt_parent().map(b_pose);
    let moved = |p: Vector<Real>| match place {
        Some(place) => transform_point(place, b_vec(&p)),
        None => b_vec(&p),
    };
    let id = match c.shape() {
        Shape::Ball(s) => create_sphere_shape(
            world,
            body.id,
            &def,
            &Sphere {
                center: moved(Vector::zeros()),
                radius: s.radius.max(SMALLEST),
            },
        ),
        Shape::Capsule(s) if s.half_height() < SMALLEST => create_sphere_shape(
            world,
            body.id,
            &def,
            &Sphere {
                center: moved(Vector::zeros()),
                radius: s.radius.max(SMALLEST),
            },
        ),
        Shape::Capsule(s) => create_capsule_shape(
            world,
            body.id,
            &def,
            &BCapsule {
                center1: moved(Vector::y() * -s.half_height()),
                center2: moved(Vector::y() * s.half_height()),
                radius: s.radius.max(SMALLEST),
            },
        ),
        Shape::TriMesh(mesh) => {
            let data = match c.position_wrt_parent() {
                Some(place) => mesh.placed(place),
                None => Some(mesh.data.clone()),
            };
            match data {
                Some(data) => create_shared_mesh_shape(world, body.id, &def, &data, VEC3_ONE),
                None => NULL_SHAPE_ID,
            }
        }
        Shape::HeightField(field) => {
            let at = host_pose(c).expect("it is a heightfield");
            let mut host = default_body_def();
            host.position = b_vec(&at.translation.vector);
            host.rotation = b_quat(&at.rotation);
            host.is_enabled = body.is_enabled();
            // (No body of ours: what reads the bodies' moves passes it by)
            host.user_data = u64::MAX;
            let host = create_body(world, &host);
            let id = create_shared_height_field_shape(world, host, &def, &field.data);
            c.host = host;
            id
        }
        flat => match flat.placed_hull(&place.unwrap_or(box3d_rust::TRANSFORM_IDENTITY)) {
            Some(hull) => create_hull_shape(world, body.id, &def, &hull),
            None => NULL_SHAPE_ID,
        },
    };
    if id == NULL_SHAPE_ID {
        tracing::warn!("physics: a collider whose shape has no volume is left out");
    }
    c.id = id;
}

/// Take a collider's shape out, and a heightfield's body with it.
fn unmake(world: &mut World, shape: ShapeId, host: BodyId) {
    if host != NULL_BODY_ID {
        if body_is_valid(world, host) {
            destroy_body(world, host);
        }
    } else if shape != NULL_SHAPE_ID && shape_is_valid(world, shape) {
        destroy_shape(world, shape, false);
    }
}

/// Have a shape's contacts worked out again at the next step: Box3D keeps
/// those of bodies at rest, and their friction with them.
fn look_again(world: &mut World, shape: ShapeId) {
    let body = world.shapes[(shape.index1 - 1) as usize].body_id;
    let mut all = Vec::new();
    contacts_on(world, body, |at| all.push(at));
    for at in all {
        world.contacts[at as usize].flags &= !contact_flags::RELATIVE_TRANSFORM_VALID;
    }
}

// ----------------------------------------------------------------------
// Contacts
// ----------------------------------------------------------------------

/// Where a contact's points are measured from: the centre of whichever of
/// its two bodies moved less.
struct Anchored {
    centre: Point<Real>,
    first: bool,
}

impl Anchored {
    fn at(&self, p: &box3d_rust::manifold::ManifoldPoint) -> Point<Real> {
        let arm = if self.first { p.anchor_a } else { p.anchor_b };
        self.centre + vec_of(arm)
    }
}

fn anchored_at(world: &World, contact: i32) -> Anchored {
    let [a, b] = world.contacts[contact as usize]
        .edges
        .each_ref()
        .map(|e| e.body_id);
    let speed = |body: i32| {
        let body = &world.bodies[body as usize];
        match body.type_ {
            BodyType::Static => 0.0,
            _ if body.set_index != AWAKE_SET => 0.0,
            _ => {
                let set = &world.solver_sets[AWAKE_SET as usize];
                vec_of(set.body_states[body.local_index as usize].linear_velocity).norm()
            }
        }
    };
    let first = speed(a) <= speed(b);
    let centre = get_body_sim(world, if first { a } else { b }).center;
    Anchored {
        centre: point_of(centre),
        first,
    }
}

fn has_met(world: &World, contact: i32) -> bool {
    world.contacts[contact as usize].manifolds.iter().any(|m| {
        m.points[..m.point_count as usize]
            .iter()
            .any(|p| p.total_normal_impulse > 0.0 || p.separation <= MET)
    })
}

/// One contact as its event tells it: the points weighted by the impulse
/// each took (the deepest when none took any), the normal of the part that
/// took the most, and the impulse of them all, N s. The normal is away from
/// the first collider, or from the second when not `from_first`. `None` with
/// no points.
fn measure(world: &World, contact: i32, from_first: bool) -> Option<Contact> {
    let base = anchored_at(world, contact);
    let mut impulse = 0.0;
    let mut weighted = Vector::zeros();
    let mut deepest: Option<(Real, Point<Real>)> = None;
    let mut normal: Option<(Real, Vector<Real>)> = None;
    for m in &world.contacts[contact as usize].manifolds {
        let mut taken = 0.0;
        for p in &m.points[..m.point_count as usize] {
            let at = base.at(p);
            let j = p.total_normal_impulse.max(0.0);
            weighted += at.coords * j;
            taken += j;
            if deepest.is_none_or(|(d, _)| p.separation < d) {
                deepest = Some((p.separation, at));
            }
        }
        impulse += taken;
        if m.point_count > 0 && normal.is_none_or(|(most, _)| taken > most) {
            normal = Some((taken, vec_of(m.normal)));
        }
    }
    let (_, deepest) = deepest?;
    let (_, normal) = normal?;
    let point = if impulse > 0.0 {
        Point::from(weighted / impulse)
    } else {
        deepest
    };
    let normal = if from_first { normal } else { -normal };
    Some(Contact {
        point: [point.x, point.y, point.z],
        normal: [normal.x, normal.y, normal.z],
        impulse,
    })
}
