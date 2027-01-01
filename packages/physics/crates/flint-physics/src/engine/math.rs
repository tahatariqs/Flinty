//! The maths physics is written in: nalgebra's 3D types at `f32`, the
//! precision Box3D simulates at.

pub use nalgebra;
pub use nalgebra::{point, vector};

/// The precision of every length, mass and angle.
pub type Real = f32;
pub type Vector<N> = nalgebra::Vector3<N>;
pub type Point<N> = nalgebra::Point3<N>;
pub type UnitVector<N> = nalgebra::UnitVector3<N>;
pub type Rotation<N> = nalgebra::UnitQuaternion<N>;
pub type Translation<N> = nalgebra::Translation3<N>;
/// A rigid pose: a turn, then a move.
pub type Isometry<N> = nalgebra::Isometry3<N>;
pub type Matrix<N> = nalgebra::Matrix3<N>;
