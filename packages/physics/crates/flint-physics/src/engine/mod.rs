//! The physics engine as the rest of Flint sees it (ADR 0147): Box3D's
//! simulation (box3d-rust) behind Flint's own bodies, colliders, joints and
//! queries.
//!
//! Box3D keeps one world of ids and free functions. Flint's side wants what
//! its passes and packages are written against: a body that can be read and
//! changed between steps, handles that outlive a change of shape, a
//! collider with a place of its own on its body, rules for how two
//! surfaces combine. So each body and collider has a record here
//! ([`RigidBody`], [`Collider`]), which the sync passes, scripts' pushes and
//! packages read and write, and [`solver::Solver`] carries the changes into
//! Box3D as a step begins and the step's results back as it ends. Only what
//! moved is carried either way, so a world at rest costs nothing.
//!
//! A package reaches these through [`prelude`] (bodies, colliders, maths,
//! queries) and [`control`] (the character controller).

pub(crate) mod arena;
pub(crate) mod beside;
mod body;
pub mod character;
mod collider;
pub(crate) mod convert;
mod distance;
pub(crate) mod joint;
mod mass;
pub mod math;
pub(crate) mod query;
pub(crate) mod shape;
pub(crate) mod solver;

/// What a character is moved with.
pub mod control {
    pub use super::character::{
        CharacterAutostep, CharacterCollision, CharacterLength, EffectiveCharacterMovement,
        KinematicCharacterController,
    };
}

/// Everything a package writes physics with: `use flint_physics::engine::prelude::*`.
/// `nalgebra` comes with it, since `vector!` and `point!` name it.
pub mod prelude {
    pub use super::body::{
        RigidBody, RigidBodyBuilder, RigidBodyHandle, RigidBodySet, RigidBodyType,
    };
    pub use super::collider::{
        Collider, ColliderBuilder, ColliderHandle, ColliderSet, CombineRule, Group,
        InteractionGroups,
    };
    pub use super::mass::MassProperties;
    pub use super::math::{
        nalgebra, point, vector, Isometry, Point, Real, Rotation, Translation, UnitVector, Vector,
    };
    pub use super::query::{
        contact, Aabb, Contact, Queries, QueryFilter, Ray, RayIntersection, ShapeCastHit,
        ShapeCastOptions,
    };
    pub use super::shape::{
        Ball, Capsule, ConvexPolyhedron, Cuboid, Cylinder, HeightField, Shape, SharedShape, TriMesh,
    };
}
