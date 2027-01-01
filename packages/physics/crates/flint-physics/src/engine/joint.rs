//! What holds two bodies together (ADR 0069), and how it drives them.

use super::arena::{Arena, Index};
use super::body::{RigidBodyHandle, RigidBodySet};
use super::convert::b_pose;
use super::math::{Isometry, Matrix, Point, Real, Rotation, UnitVector, Vector};
use box3d_rust::id::{BodyId, JointId, NULL_JOINT_ID};
use box3d_rust::joint::{
    create_filter_joint, create_prismatic_joint, create_revolute_joint, create_spherical_joint,
    create_weld_joint, joint_set_drive, prismatic_joint_enable_limit, prismatic_joint_set_limits,
    revolute_joint_enable_limit, revolute_joint_set_limits, spherical_joint_enable_twist_limit,
    spherical_joint_set_twist_limits, JointDrive,
};
use box3d_rust::types::{
    default_filter_joint_def, default_prismatic_joint_def, default_revolute_joint_def,
    default_spherical_joint_def, default_weld_joint_def, JointDef,
};
use box3d_rust::world::World;
use nalgebra::UnitQuaternion;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum JointKind {
    /// Turns about one axis
    Hinge,
    /// Slides along one
    Prismatic,
    /// Turns any way about a point
    Spherical,
    /// Does neither
    Fixed,
    /// Is free: the two only don't meet each other while it lasts
    Free,
}

/// The pull toward a target: an angle in radians, or a distance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Motor {
    pub target: Real,
    pub stiffness: Real,
    pub damping: Real,
    /// `f32::MAX` for no end to it
    pub max_force: Real,
    /// The stiffness and damping as they are, in newtons: otherwise they
    /// are for each kilogram the joint moves
    pub force_based: bool,
}

/// A joint between `frame1` on its first body and `frame2` on its second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Joint {
    pub kind: JointKind,
    /// Its X is a hinge's axis, and a slide's
    pub frame1: Isometry<Real>,
    pub frame2: Isometry<Real>,
    /// Which of the frames' axes the motor and the limits are about: X,
    /// but for a spherical joint told otherwise
    pub axis: usize,
    pub motor: Option<Motor>,
    pub limits: Option<[Real; 2]>,
    /// The two bodies still meet each other
    pub contacts_enabled: bool,
}

impl Joint {
    pub fn new(kind: JointKind, frame1: Isometry<Real>, frame2: Isometry<Real>) -> Self {
        Self {
            kind,
            frame1,
            frame2,
            axis: 0,
            motor: None,
            limits: None,
            contacts_enabled: false,
        }
    }

    /// Whether only its motor or its limits tell it from `other`.
    fn same_frames(&self, other: &Self) -> bool {
        self.kind == other.kind
            && self.frame1 == other.frame1
            && self.frame2 == other.frame2
            && self.axis == other.axis
            && self.contacts_enabled == other.contacts_enabled
    }

    /// How far a hinge has turned, or a slide has gone, between two bodies.
    pub fn coordinate(&self, at1: &Isometry<Real>, at2: &Isometry<Real>) -> Option<Real> {
        let (f1, f2) = (at1 * self.frame1, at2 * self.frame2);
        match self.kind {
            JointKind::Hinge => Some(twist(&(f1.rotation.inverse() * f2.rotation), 0)),
            JointKind::Prismatic => {
                let apart = f2.translation.vector - f1.translation.vector;
                Some(apart.dot(&(f1.rotation * Vector::x())))
            }
            JointKind::Spherical | JointKind::Fixed | JointKind::Free => None,
        }
    }
}

/// How far `q` turns about one of its frame's axes, in [-pi, pi].
pub(crate) fn twist(q: &Rotation<Real>, axis: usize) -> Real {
    let angle = 2.0 * q.coords[axis].atan2(q.w);
    if angle > PI {
        angle - TAU
    } else if angle < -PI {
        angle + TAU
    } else {
        angle
    }
}

/// A rotation that takes X to `axis`, the same one for the same axis every
/// time: a hinge's angle is measured from it. (Duff et al., "Building an
/// Orthonormal Basis, Revisited".)
pub(crate) fn about(axis: UnitVector<Real>) -> Rotation<Real> {
    let sign = 1.0f32.copysign(axis.z);
    let a = -1.0 / (sign + axis.z);
    let b = axis.x * axis.y * a;
    let turned = Matrix::from_columns(&[
        axis.into_inner(),
        Vector::new(1.0 + sign * axis.x * axis.x * a, sign * b, -sign * axis.x),
        Vector::new(b, sign + axis.y * axis.y * a, -axis.y),
    ]);
    UnitQuaternion::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(turned))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(crate) struct JointHandle(Index);

/// A joint and the bodies it holds.
#[derive(Clone, Debug)]
pub(crate) struct BodyJoint {
    pub body1: RigidBodyHandle,
    pub body2: RigidBodyHandle,
    pub data: Joint,
    listed: bool,
    /// What Box3D has of it
    made: Option<Joint>,
    id: JointId,
}

#[derive(Default)]
pub(crate) struct JointSet {
    arena: Arena<BodyJoint>,
    changed: Vec<JointHandle>,
    /// Box3D's joints whose own are gone
    gone: Vec<JointId>,
}

impl JointSet {
    pub fn len(&self) -> usize {
        self.arena.len()
    }

    pub fn get(&self, handle: JointHandle) -> Option<&BodyJoint> {
        self.arena.get(handle.0)
    }

    pub fn get_mut(&mut self, handle: JointHandle) -> Option<&mut BodyJoint> {
        let joint = self.arena.get_mut(handle.0)?;
        if !joint.listed {
            joint.listed = true;
            self.changed.push(handle);
        }
        Some(joint)
    }

    pub fn iter(&self) -> impl Iterator<Item = (JointHandle, &BodyJoint)> {
        self.arena.iter().map(|(i, j)| (JointHandle(i), j))
    }

    pub fn insert(
        &mut self,
        body1: RigidBodyHandle,
        body2: RigidBodyHandle,
        data: Joint,
    ) -> JointHandle {
        let handle = JointHandle(self.arena.insert(BodyJoint {
            body1,
            body2,
            data,
            listed: true,
            made: None,
            id: NULL_JOINT_ID,
        }));
        self.changed.push(handle);
        handle
    }

    /// Take a joint out, and wake what it held.
    pub fn remove(&mut self, handle: JointHandle, bodies: &mut RigidBodySet) {
        let Some(joint) = self.arena.remove(handle.0) else {
            return;
        };
        if joint.id != NULL_JOINT_ID {
            self.gone.push(joint.id);
        }
        for body in [joint.body1, joint.body2] {
            if let Some(body) = bodies.get_mut(body).filter(|b| b.is_dynamic()) {
                body.wake_up();
            }
        }
    }

    pub fn remove_of_body(&mut self, body: RigidBodyHandle, bodies: &mut RigidBodySet) {
        let held: Vec<JointHandle> = self
            .iter()
            .filter(|(_, j)| j.body1 == body || j.body2 == body)
            .map(|(h, _)| h)
            .collect();
        for handle in held {
            self.remove(handle, bodies);
        }
    }

    pub(super) fn take_gone(&mut self) -> Vec<JointId> {
        std::mem::take(&mut self.gone)
    }

    /// Make every joint changed since this was last asked what it now is.
    /// One whose bodies aren't both in Box3D yet waits.
    pub(super) fn carry(&mut self, world: &mut World, bodies: &RigidBodySet) {
        for handle in std::mem::take(&mut self.changed) {
            let Some(joint) = self.arena.get_mut(handle.0) else {
                continue;
            };
            joint.listed = false;
            let id_of = |h| bodies.get(h).map(|b| b.id).filter(|id| id.index1 != 0);
            let (Some(a), Some(b)) = (id_of(joint.body1), id_of(joint.body2)) else {
                joint.listed = true;
                self.changed.push(handle);
                continue;
            };
            let data = joint.data;
            if !joint.made.is_some_and(|made| made.same_frames(&data)) {
                if joint.made.is_some() {
                    box3d_rust::joint::destroy_joint(world, joint.id, false);
                }
                joint.id = data.make(world, a, b);
            }
            data.tune(world, joint.id);
            joint.made = Some(data);
        }
    }
}

impl Joint {
    fn make(&self, world: &mut World, a: BodyId, b: BodyId) -> JointId {
        // Box3D's hinge turns about Z and a spherical joint's twist is
        // about it; its slide goes along X
        let turn = match (self.kind, self.axis) {
            (JointKind::Hinge, _) | (JointKind::Spherical, 0) => {
                Rotation::from_axis_angle(&Vector::y_axis(), FRAC_PI_2)
            }
            (JointKind::Spherical, 1) => Rotation::from_axis_angle(&Vector::x_axis(), -FRAC_PI_2),
            _ => Rotation::identity(),
        };
        let fill = |base: &mut JointDef| {
            base.body_id_a = a;
            base.body_id_b = b;
            base.local_frame_a = b_pose(&(self.frame1 * turn));
            base.local_frame_b = b_pose(&(self.frame2 * turn));
            base.collide_connected = self.contacts_enabled;
        };
        match self.kind {
            JointKind::Hinge => {
                let mut def = default_revolute_joint_def();
                fill(&mut def.base);
                create_revolute_joint(world, &def)
            }
            JointKind::Prismatic => {
                let mut def = default_prismatic_joint_def();
                fill(&mut def.base);
                create_prismatic_joint(world, &def)
            }
            JointKind::Spherical => {
                let mut def = default_spherical_joint_def();
                fill(&mut def.base);
                create_spherical_joint(world, &def)
            }
            JointKind::Fixed => {
                let mut def = default_weld_joint_def();
                fill(&mut def.base);
                create_weld_joint(world, &def)
            }
            JointKind::Free => {
                let mut def = default_filter_joint_def();
                fill(&mut def.base);
                create_filter_joint(world, &def)
            }
        }
    }

    /// Its motor and its limits.
    fn tune(&self, world: &mut World, id: JointId) {
        if matches!(self.kind, JointKind::Fixed | JointKind::Free) {
            return;
        }
        let drive = self.motor.map(|m| JointDrive {
            target: m.target,
            stiffness: m.stiffness,
            damping: m.damping,
            max_force: m.max_force,
            per_mass: !m.force_based,
        });
        joint_set_drive(world, id, drive);
        let limited = self.limits.is_some();
        match self.kind {
            JointKind::Hinge => {
                revolute_joint_enable_limit(world, id, limited);
                if let Some([low, high]) = self.limits {
                    revolute_joint_set_limits(world, id, low, high);
                }
            }
            JointKind::Prismatic => {
                prismatic_joint_enable_limit(world, id, limited);
                if let Some([low, high]) = self.limits {
                    prismatic_joint_set_limits(world, id, low, high);
                }
            }
            JointKind::Spherical => {
                spherical_joint_enable_twist_limit(world, id, limited);
                if let Some([low, high]) = self.limits {
                    spherical_joint_set_twist_limits(world, id, low, high);
                }
            }
            JointKind::Fixed | JointKind::Free => {}
        }
    }
}

/// A joint's frame at a point of a body, its X along `axis` there.
pub(crate) fn frame(at: Point<Real>, axis: UnitVector<Real>) -> Isometry<Real> {
    Isometry::from_parts(at.coords.into(), about(axis))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn about_takes_x_to_the_axis_and_stays_a_rotation() {
        for v in [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
            [0.3, -0.7, 0.2],
        ] {
            let axis = UnitVector::new_normalize(Vector::from(v));
            let q = about(axis);
            assert!((q * Vector::x() - *axis).norm() < 1e-5, "{v:?}");
            assert!((q.norm() - 1.0).abs() < 1e-5);
        }
    }

    #[test]
    fn a_twist_is_the_short_way_round() {
        for degrees in [-170.0f32, -90.0, 0.0, 35.0, 179.0] {
            let angle = degrees.to_radians();
            let q = Rotation::from_axis_angle(&Vector::x_axis(), angle);
            assert!((twist(&q, 0) - angle).abs() < 1e-5, "{degrees}");
            let other = Rotation::new_unchecked(-q.into_inner());
            assert!(
                (twist(&other, 0) - angle).abs() < 1e-5,
                "{degrees}, its double"
            );
        }
    }
}
