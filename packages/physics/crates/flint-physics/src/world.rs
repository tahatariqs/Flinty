//! Flint's bodies, colliders and joints, and the Box3D world that moves them

use crate::engine::joint::{BodyJoint, Joint, JointHandle, JointSet};
use crate::engine::prelude::*;
use crate::engine::solver::{CollisionEvent, Solver};
use std::sync::atomic::{AtomicU64, Ordering};

/// Where every [`PhysicsWorld::static_generation`] comes from: one counter
/// for the process, so a world made for a new scene never repeats a number
/// an old one had, and a navigation grid baked from the old (#969) can't
/// take the new scene for it.
static NEXT_STATIC_GENERATION: AtomicU64 = AtomicU64::new(1);

fn next_static_generation() -> u64 {
    NEXT_STATIC_GENERATION.fetch_add(1, Ordering::Relaxed)
}

/// The most changes [`PhysicsWorld::static_changes_since`] remembers; a
/// grid further behind than that bakes everything again (#1775).
pub(crate) const STATIC_LOG: usize = 64;

/// The bodies, colliders and joints as they are between steps, and the
/// solver that carries them into Box3D and steps them (ADR 0147).
pub struct PhysicsWorld {
    pub(crate) rigid_body_set: RigidBodySet,
    pub(crate) collider_set: ColliderSet,
    pub(crate) joint_set: JointSet,
    pub(crate) gravity: Vector<Real>,
    pub(crate) solver: Solver,
    /// Changes whenever a collider on a fixed body comes, goes or turns
    /// sensor: what a navigation grid is baked from (#969)
    pub(crate) static_generation: u64,
    /// Where the fixed colliders changed, oldest first: each change's box
    /// (world space) and the generation it made (#1775)
    static_changes: std::collections::VecDeque<(u64, Aabb)>,
    /// The generation `static_changes` is complete from: every change
    /// since it is in the log
    static_log_from: u64,
    /// What the last step's contacts and triggers began and ended
    collisions: Vec<CollisionEvent>,
}

impl PhysicsWorld {
    /// Create a new physics world with Earth's gravity
    /// ([`EARTH`](crate::gravity::EARTH); a scene's entry sets its own, #1774)
    pub fn new() -> Self {
        let [gx, gy, gz] = crate::gravity::EARTH;
        let gravity = vector![gx, gy, gz];
        let static_generation = next_static_generation();
        Self {
            rigid_body_set: RigidBodySet::default(),
            collider_set: ColliderSet::default(),
            joint_set: JointSet::default(),
            gravity,
            solver: Solver::new(&gravity),
            static_generation,
            static_changes: std::collections::VecDeque::new(),
            static_log_from: static_generation,
            collisions: Vec::new(),
        }
    }

    /// Step the physics simulation by dt seconds
    pub fn step(&mut self, dt: f32) {
        self.collisions = self.solver.step(
            dt,
            &self.gravity,
            &mut self.rigid_body_set,
            &mut self.collider_set,
            &mut self.joint_set,
        );
    }

    /// Bring the queries up to the colliders added, moved, reshaped and
    /// removed since the last step (#2269), so a ray cast before the next
    /// step meets a collider made between steps: a streamed tile's
    /// heightfield, a chunk's bodies, the scene's own before its first
    /// step. Otherwise only a step brings them up. With nothing changed it
    /// is a few length checks. Returns whether it did anything.
    pub fn catch_up_queries(&mut self) -> bool {
        self.solver.flush(
            &mut self.rigid_body_set,
            &mut self.collider_set,
            &mut self.joint_set,
        )
    }

    /// Drain the last step's collision events
    pub(crate) fn drain_collision_events(&mut self) -> Vec<CollisionEvent> {
        std::mem::take(&mut self.collisions)
    }

    /// Rays and shape casts against the colliders
    pub(crate) fn queries(&self) -> Queries<'_> {
        self.solver.queries()
    }

    /// Room for `more` bodies with a collider each, which come at once.
    pub(crate) fn make_room(&mut self, more: usize) {
        self.rigid_body_set.make_room(more);
        self.collider_set.make_room(more);
    }

    /// Insert a rigid body and return its handle
    pub fn insert_rigid_body(&mut self, body: RigidBody) -> RigidBodyHandle {
        self.rigid_body_set.insert(body)
    }

    /// Insert a collider attached to a rigid body
    pub fn insert_collider_with_parent(
        &mut self,
        collider: Collider,
        parent: RigidBodyHandle,
    ) -> ColliderHandle {
        let fixed = self.is_fixed_body(parent);
        let handle =
            self.collider_set
                .insert_with_parent(collider, parent, &mut self.rigid_body_set);
        if fixed {
            // Placed on its body by the insert
            let region = self.collider_set[handle].compute_aabb();
            self.touch_static(region);
        }
        handle
    }

    /// A number that changes whenever the fixed colliders change (one
    /// added, removed or made a sensor), and is never the same for two
    /// worlds.
    pub fn static_generation(&self) -> u64 {
        self.static_generation
    }

    /// The fixed colliders changed within `region` (world space): a
    /// collider there came, went, turned sensor or changed shape.
    pub(crate) fn touch_static(&mut self, region: Aabb) {
        self.static_generation = next_static_generation();
        self.static_changes
            .push_back((self.static_generation, region));
        if self.static_changes.len() > STATIC_LOG {
            if let Some((generation, _)) = self.static_changes.pop_front() {
                self.static_log_from = generation;
            }
        }
    }

    /// Where the fixed colliders changed since `generation`, one box a
    /// change, for something baked from them at that generation (a
    /// navigation grid) to redo only there. `None` when that generation
    /// isn't one this world had, or is older than the log remembers
    /// ([`STATIC_LOG`] changes): the caller starts again. Generations are
    /// unique to the process, so one from another world is never taken
    /// for this one's.
    pub(crate) fn static_changes_since(&self, generation: u64) -> Option<Vec<Aabb>> {
        if generation == self.static_log_from {
            return Some(self.static_changes.iter().map(|&(_, b)| b).collect());
        }
        let at = self
            .static_changes
            .iter()
            .position(|&(g, _)| g == generation)?;
        Some(
            self.static_changes
                .iter()
                .skip(at + 1)
                .map(|&(_, b)| b)
                .collect(),
        )
    }

    fn is_fixed_body(&self, handle: RigidBodyHandle) -> bool {
        self.rigid_body_set
            .get(handle)
            .is_some_and(|b| b.body_type().is_fixed())
    }

    /// Whether a collider hangs on a fixed body.
    pub(crate) fn is_fixed_collider(&self, handle: ColliderHandle) -> bool {
        self.collider_set
            .get(handle)
            .and_then(|c| c.parent())
            .is_some_and(|b| self.is_fixed_body(b))
    }

    /// Remove a rigid body and its attached colliders
    pub fn remove_rigid_body(&mut self, handle: RigidBodyHandle) {
        if self.is_fixed_body(handle) {
            let regions: Vec<Aabb> = self.rigid_body_set[handle]
                .colliders()
                .iter()
                .filter_map(|&c| self.collider_set.get(c))
                .map(|c| c.compute_aabb())
                .collect();
            for region in regions {
                self.touch_static(region);
            }
        }
        self.rigid_body_set
            .remove(handle, &mut self.collider_set, &mut self.joint_set);
    }

    /// Remove a standalone collider
    pub fn remove_collider(&mut self, handle: ColliderHandle) {
        if self.is_fixed_collider(handle) {
            let region = self.collider_set[handle].compute_aabb();
            self.touch_static(region);
        }
        self.collider_set.remove(handle, &mut self.rigid_body_set);
    }

    /// Insert a joint between two bodies (`body1` = parent, `body2` = child)
    pub(crate) fn insert_joint(
        &mut self,
        body1: RigidBodyHandle,
        body2: RigidBodyHandle,
        data: Joint,
    ) -> JointHandle {
        self.joint_set.insert(body1, body2, data)
    }

    /// Remove a joint, waking its bodies
    pub(crate) fn remove_joint(&mut self, handle: JointHandle) {
        self.joint_set.remove(handle, &mut self.rigid_body_set);
    }

    /// Mutable access to a joint (motor targets, limits)
    pub(crate) fn get_joint_mut(&mut self, handle: JointHandle) -> Option<&mut BodyJoint> {
        self.joint_set.get_mut(handle)
    }

    /// Number of live joints
    pub fn joint_count(&self) -> usize {
        self.joint_set.len()
    }

    /// Get a rigid body by handle
    pub fn get_rigid_body(&self, handle: RigidBodyHandle) -> Option<&RigidBody> {
        self.rigid_body_set.get(handle)
    }

    /// Get a mutable rigid body by handle
    pub fn get_rigid_body_mut(&mut self, handle: RigidBodyHandle) -> Option<&mut RigidBody> {
        self.rigid_body_set.get_mut(handle)
    }

    /// Cast a ray and return the first hit, of the colliders `groups` lets
    /// through (`None`: every one)
    pub fn cast_ray(
        &self,
        origin: [f32; 3],
        direction: [f32; 3],
        max_distance: f32,
        exclude_collider: Option<ColliderHandle>,
        groups: Option<InteractionGroups>,
    ) -> Option<RaycastHit> {
        let ray = Ray::new(
            point![origin[0], origin[1], origin[2]],
            vector![direction[0], direction[1], direction[2]],
        );

        let mut filter = QueryFilter::new();
        if let Some(collider) = exclude_collider {
            filter = filter.exclude_collider(collider);
        }
        if let Some(groups) = groups {
            filter = filter.groups(groups);
        }

        self.queries()
            .cast_ray_and_get_normal(&self.collider_set, &ray, max_distance, true, filter)
            .map(|(collider_handle, intersection)| {
                let point = ray.point_at(intersection.time_of_impact);
                RaycastHit {
                    collider_handle,
                    distance: intersection.time_of_impact,
                    point: [point.x, point.y, point.z],
                    normal: [
                        intersection.normal.x,
                        intersection.normal.y,
                        intersection.normal.z,
                    ],
                }
            })
    }
}

/// Result of a raycast query
#[derive(Debug, Clone)]
pub struct RaycastHit {
    pub collider_handle: ColliderHandle,
    pub distance: f32,
    pub point: [f32; 3],
    pub normal: [f32; 3],
}

impl Default for PhysicsWorld {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_create_physics_world() {
        let world = PhysicsWorld::new();
        assert_eq!(world.rigid_body_set.len(), 0);
        assert_eq!(world.collider_set.len(), 0);
    }

    #[test]
    fn test_insert_body_and_collider() {
        let mut world = PhysicsWorld::new();

        let body = RigidBodyBuilder::dynamic()
            .translation(vector![0.0, 5.0, 0.0])
            .build();
        let handle = world.insert_rigid_body(body);

        let collider = ColliderBuilder::ball(0.5).build();
        world.insert_collider_with_parent(collider, handle);

        assert_eq!(world.rigid_body_set.len(), 1);
        assert_eq!(world.collider_set.len(), 1);
    }

    #[test]
    fn test_gravity_simulation() {
        let mut world = PhysicsWorld::new();

        let body = RigidBodyBuilder::dynamic()
            .translation(vector![0.0, 10.0, 0.0])
            .build();
        let handle = world.insert_rigid_body(body);

        let collider = ColliderBuilder::ball(0.5).build();
        world.insert_collider_with_parent(collider, handle);

        let initial_y = world.get_rigid_body(handle).unwrap().translation().y;

        // Step several times
        for _ in 0..60 {
            world.step(1.0 / 60.0);
        }

        let final_y = world.get_rigid_body(handle).unwrap().translation().y;

        // Object should have fallen due to gravity
        assert!(final_y < initial_y);
    }
}
