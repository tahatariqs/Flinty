//! One body holding another (ADR 0148): a joint made and let go by a
//! package, between two bodies already there, where a `joint` component's
//! lasts as long as its entity. A hand closes on a cup, and opens.

use crate::engine::joint::{Joint, JointHandle, JointKind};
use crate::engine::prelude::*;
use crate::PhysicsSystem;

/// A hold, until it is let go or either body is gone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hold(JointHandle);

impl PhysicsSystem {
    /// Hold `held` as rigidly as Box3D can, its `at_held` kept on the
    /// `at_holder` of the other (a pose in each body's own frame). They
    /// don't touch each other while it lasts. `None` unless both bodies are
    /// there and differ.
    pub fn hold(
        &mut self,
        holder: RigidBodyHandle,
        at_holder: Isometry<Real>,
        held: RigidBodyHandle,
        at_held: Isometry<Real>,
    ) -> Option<Hold> {
        let handle = self.join(holder, held, JointKind::Fixed, at_holder, at_held)?;
        for body in [holder, held] {
            if let Some(body) = self.bodies_mut().get_mut(body).filter(|b| b.is_dynamic()) {
                body.wake_up();
            }
        }
        Some(handle)
    }

    /// Let two bodies pass through each other until this is let go, and
    /// hold neither: an opening hand, and what it throws.
    pub fn pass(&mut self, a: RigidBodyHandle, b: RigidBodyHandle) -> Option<Hold> {
        let middle = Isometry::identity();
        self.join(a, b, JointKind::Free, middle, middle)
    }

    fn join(
        &mut self,
        a: RigidBodyHandle,
        b: RigidBodyHandle,
        kind: JointKind,
        at_a: Isometry<Real>,
        at_b: Isometry<Real>,
    ) -> Option<Hold> {
        let bodies = self.bodies();
        if a == b || !bodies.contains(a) || !bodies.contains(b) {
            return None;
        }
        let joint = Joint::new(kind, at_a, at_b);
        Some(Hold(self.physics_world.insert_joint(a, b, joint)))
    }

    /// Whether a hold still holds: a body removed takes its holds with it.
    pub fn holds(&self, hold: Hold) -> bool {
        self.physics_world.joint_set.get(hold.0).is_some()
    }

    /// Let go, waking both. Nothing when it is gone already.
    pub fn let_go(&mut self, hold: Hold) {
        self.physics_world.remove_joint(hold.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use flint_ecs::FlintWorld;
    use toml::Value;

    fn ball(world: &mut FlintWorld, name: &str, at: [f64; 3]) -> flint_core::EntityId {
        let id = world.spawn(name.to_string()).unwrap();
        let table = |text: &str| Value::Table(toml::from_str(text).unwrap());
        world
            .set_component(id, "transform", table(&format!("position = {at:?}")))
            .unwrap();
        world
            .set_component(id, "collider", table("shape = \"sphere\"\nradius = 0.1"))
            .unwrap();
        world
            .set_component(
                id,
                "rigidbody",
                table("body_type = \"dynamic\"\nmass = 1.0"),
            )
            .unwrap();
        id
    }

    #[test]
    fn a_hold_carries_what_it_holds_and_lets_it_fall() {
        let mut world = FlintWorld::new();
        let hand = ball(&mut world, "hand", [0.0, 2.0, 0.0]);
        let cup = ball(&mut world, "cup", [0.3, 2.0, 0.0]);
        let mut physics = PhysicsSystem::new();
        physics.initialize(&mut world).unwrap();
        let (h, c) = (
            physics.body_of(hand).unwrap(),
            physics.body_of(cup).unwrap(),
        );
        if let Some(body) = physics.bodies_mut().get_mut(h) {
            body.set_gravity_scale(0.0, true);
        }
        let apart = Isometry::translation(0.3, 0.0, 0.0);
        assert!(physics.hold(h, apart, h, apart).is_none());
        let hold = physics.hold(h, apart, c, Isometry::identity()).unwrap();
        for _ in 0..60 {
            if let Some(body) = physics.bodies_mut().get_mut(h) {
                body.set_linvel(vector![0.0, 1.0, 0.0], true);
            }
            physics.step(&mut world, 1.0 / 60.0);
        }
        let y = |p: &PhysicsSystem, b| p.bodies().get(b).unwrap().translation().y;
        assert!(physics.holds(hold));
        assert!(
            (y(&physics, h) - y(&physics, c)).abs() < 0.05,
            "hand {} cup {}",
            y(&physics, h),
            y(&physics, c)
        );
        physics.let_go(hold);
        assert!(!physics.holds(hold));
        let before = y(&physics, c);
        for _ in 0..60 {
            physics.step(&mut world, 1.0 / 60.0);
        }
        assert!(y(&physics, c) < before - 1.0);
        // A body gone takes its hold with it
        let hold = physics.hold(h, apart, c, Isometry::identity()).unwrap();
        physics.remove_entity(cup);
        assert!(!physics.holds(hold));
        physics.let_go(hold);
    }

    #[test]
    fn two_bodies_pass_until_they_are_let_go() {
        let mut world = FlintWorld::new();
        let floor = ball(&mut world, "floor", [0.0, 0.0, 0.0]);
        let cup = ball(&mut world, "cup", [0.0, 0.5, 0.0]);
        let mut physics = PhysicsSystem::new();
        physics.initialize(&mut world).unwrap();
        let (f, c) = (
            physics.body_of(floor).unwrap(),
            physics.body_of(cup).unwrap(),
        );
        let hang = |p: &mut PhysicsSystem| {
            let body = p.bodies_mut().get_mut(f).unwrap();
            body.set_gravity_scale(0.0, true);
        };
        hang(&mut physics);
        let pass = physics.pass(f, c).unwrap();
        for _ in 0..30 {
            physics.step(&mut world, 1.0 / 60.0);
        }
        let y = |p: &PhysicsSystem, b| p.bodies().get(b).unwrap().translation().y;
        // Through it, and it was not touched
        assert!(y(&physics, c) < -0.5);
        assert!(y(&physics, f).abs() < 1e-4);
        // Let go, they meet again
        physics.let_go(pass);
        let body = physics.bodies_mut().get_mut(c).unwrap();
        body.set_translation(vector![0.0, 0.5, 0.0], true);
        body.set_linvel(Vector::zeros(), true);
        for _ in 0..30 {
            physics.step(&mut world, 1.0 / 60.0);
        }
        assert!(y(&physics, f) < -0.01);
    }
}
