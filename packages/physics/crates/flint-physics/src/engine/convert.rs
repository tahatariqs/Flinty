//! Between nalgebra's types and Box3D's.

use super::math::{Isometry, Matrix, Point, Real, Rotation, Vector};
use box3d_rust::math_functions::{Aabb as BAabb, Matrix3, Quat, Transform, Vec3};
use nalgebra::Quaternion;

pub(crate) fn b_vec(v: &Vector<Real>) -> Vec3 {
    Vec3 {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}

pub(crate) fn b_point(p: &Point<Real>) -> Vec3 {
    b_vec(&p.coords)
}

pub(crate) fn vec_of(v: Vec3) -> Vector<Real> {
    Vector::new(v.x, v.y, v.z)
}

pub(crate) fn point_of(v: Vec3) -> Point<Real> {
    Point::new(v.x, v.y, v.z)
}

pub(crate) fn b_quat(q: &Rotation<Real>) -> Quat {
    Quat {
        v: Vec3 {
            x: q.i,
            y: q.j,
            z: q.k,
        },
        s: q.w,
    }
}

pub(crate) fn b_pose(iso: &Isometry<Real>) -> Transform {
    Transform {
        p: b_vec(&iso.translation.vector),
        q: b_quat(&iso.rotation),
    }
}

/// Box3D keeps its quaternions at unit length to rounding, as nalgebra
/// wants them: taken as they are, so a pose read back is the one written.
pub(crate) fn pose_of(t: Transform) -> Isometry<Real> {
    Isometry::from_parts(
        vec_of(t.p).into(),
        Rotation::new_unchecked(Quaternion::new(t.q.s, t.q.v.x, t.q.v.y, t.q.v.z)),
    )
}

pub(crate) fn b_matrix(m: &Matrix<Real>) -> Matrix3 {
    let column = |i| Vec3 {
        x: m[(0, i)],
        y: m[(1, i)],
        z: m[(2, i)],
    };
    Matrix3 {
        cx: column(0),
        cy: column(1),
        cz: column(2),
    }
}

pub(crate) fn matrix_of(m: Matrix3) -> Matrix<Real> {
    Matrix::from_columns(&[vec_of(m.cx), vec_of(m.cy), vec_of(m.cz)])
}

pub(crate) fn b_aabb(lower: &Point<Real>, upper: &Point<Real>) -> BAabb {
    BAabb {
        lower_bound: b_point(lower),
        upper_bound: b_point(upper),
    }
}
