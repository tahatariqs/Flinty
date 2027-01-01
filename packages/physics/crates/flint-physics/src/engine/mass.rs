//! A body's mass, its centre and its inertia.

use super::math::{Isometry, Matrix, Point, Real, Vector};
use nalgebra::SymmetricEigen;

/// Mass, centre of mass and inertia about that centre, in a body's (or a
/// shape's) own frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProperties {
    /// The centre of mass.
    pub local_com: Point<Real>,
    mass: Real,
    /// About the centre of mass, along the frame's axes
    inertia: Matrix<Real>,
}

impl Default for MassProperties {
    fn default() -> Self {
        Self::zero()
    }
}

impl MassProperties {
    /// Nothing at the origin.
    pub fn zero() -> Self {
        Self {
            local_com: Point::origin(),
            mass: 0.0,
            inertia: Matrix::zeros(),
        }
    }

    /// `mass` at `local_com`, with the inertia about each of the frame's
    /// axes through that centre.
    pub fn new(local_com: Point<Real>, mass: Real, principal_inertia: Vector<Real>) -> Self {
        Self::with_inertia(local_com, mass, Matrix::from_diagonal(&principal_inertia))
    }

    /// `mass` at `local_com`, with an inertia matrix about that centre.
    pub fn with_inertia(local_com: Point<Real>, mass: Real, inertia: Matrix<Real>) -> Self {
        Self {
            local_com,
            mass,
            inertia,
        }
    }

    pub fn mass(&self) -> Real {
        self.mass
    }

    pub fn inv_mass(&self) -> Real {
        if self.mass > 0.0 {
            1.0 / self.mass
        } else {
            0.0
        }
    }

    /// The inertia about the centre of mass, along the frame's axes.
    pub fn inertia(&self) -> &Matrix<Real> {
        &self.inertia
    }

    /// The inertia about its principal axes: along x, y and z for a shape
    /// standing square in its frame, in no particular order for one that
    /// doesn't.
    pub fn principal_inertia(&self) -> Vector<Real> {
        let i = &self.inertia;
        let off = i[(0, 1)].abs().max(i[(0, 2)].abs()).max(i[(1, 2)].abs());
        if off <= 1e-6 * i.diagonal().amax() {
            return i.diagonal();
        }
        SymmetricEigen::new(*i).eigenvalues
    }

    /// The same shape weighing `mass`: its inertia with it when
    /// `adjust_inertia`.
    pub fn set_mass(&mut self, mass: Real, adjust_inertia: bool) {
        if adjust_inertia && self.mass > 0.0 {
            self.inertia *= mass / self.mass;
        }
        self.mass = mass;
    }

    /// As seen from a frame the shape's own is placed in by `pose`.
    pub fn transform_by(&self, pose: &Isometry<Real>) -> Self {
        let r = pose.rotation.to_rotation_matrix();
        Self {
            local_com: pose * self.local_com,
            mass: self.mass,
            inertia: r.matrix() * self.inertia * r.matrix().transpose(),
        }
    }

    /// Two masses as one.
    pub(crate) fn plus(&self, other: &Self) -> Self {
        if other.mass <= 0.0 {
            return *self;
        }
        if self.mass <= 0.0 {
            return *other;
        }
        let mass = self.mass + other.mass;
        let com = Point::from(
            (self.local_com.coords * self.mass + other.local_com.coords * other.mass) / mass,
        );
        let shifted = |p: &Self| {
            let d = p.local_com - com;
            p.inertia + (Matrix::identity() * d.norm_squared() - d * d.transpose()) * p.mass
        };
        Self {
            local_com: com,
            mass,
            inertia: shifted(self) + shifted(other),
        }
    }
}
