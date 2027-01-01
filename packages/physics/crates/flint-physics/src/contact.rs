//! Where and how hard a contact began (#1772), and what a body is touching
//! now (#1649).
//!
//! Box3D makes a contact as two boxes near each other, before the two
//! touch, so that the step they meet in stops them where they meet. What a
//! game is told of is the meeting: [`Solver::step`](crate::engine::solver)
//! hands over a pair's `Started` from the step that first pushed the two
//! apart, with what that step's solve did. Its impulse is the impact's, and
//! its point the points it took it at, weighted by what each took.
//!
//! What a body is touching now, rather than what began, is
//! [`PhysicsSystem::contacts_of`]: the same measure over the contacts as the
//! last step left them, for a package's fixed step to read.

use crate::PhysicsSystem;
use flint_core::EntityId;
use flint_runtime::Contact;

/// One thing a body is touching, as the last step left it (#1649):
/// [`PhysicsSystem::contacts_of`]'s answer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyContact {
    /// The entity touched (a host's trimesh or heightfield is its entity's)
    pub other: EntityId,
    /// Where they touch, the normal from the body towards `other`, and the
    /// impulse the last step's solve pushed the two apart with, N s: about
    /// the body's weight times the step for one resting on `other`, about
    /// its mass times the speed it lost for one that hit it in that step.
    pub contact: Contact,
}

impl PhysicsSystem {
    /// What an entity's body is touching as of the last step: one entry
    /// for each collider pair that has met and not parted (sensors are
    /// never among them), ordered by `other`, so a run reads them in
    /// the same order every time. Empty before the body's first step, and
    /// for an entity with no body or collider.
    ///
    /// A touch is listed from the step whose `CollisionStarted` is
    /// published, the one that first pushed the two apart, until the step
    /// whose `CollisionEnded` is.
    ///
    /// A package's `fixed_update` (ADR 0137 3a: `flint_physics::of
    /// (ctx.resources)`) reads it before the step it pushes into, so it is
    /// what the last step's solve did, as [`queries`](Self::queries) is
    /// that step's world: a vehicle's `contact_normal` and `impact`.
    pub fn contacts_of(&self, entity: EntityId) -> Vec<BodyContact> {
        let w = &self.physics_world;
        // The body's colliders, or the entity's own one when it has no
        // body (a host's trimesh)
        let on_body = self
            .body_of(entity)
            .and_then(|b| w.rigid_body_set.get(b))
            .map_or(&[][..], |b| b.colliders());
        let alone = if on_body.is_empty() {
            self.collider_of(entity)
        } else {
            None
        };
        let mut out = Vec::new();
        for own in on_body.iter().copied().chain(alone) {
            for (theirs, contact) in w.solver.touching(&w.collider_set, own) {
                if let Some(other) = self.sync.entity_of(theirs) {
                    out.push(BodyContact { other, contact });
                }
            }
        }
        out.sort_by_key(|c| c.other);
        out
    }
}
