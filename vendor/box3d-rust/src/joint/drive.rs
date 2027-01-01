// A joint's drive: the pull toward a target along the one axis of a prismatic,
// revolute or spherical joint (its twist). Not in upstream Box3D, whose springs
// are told as a frequency and a damping ratio, cap only a revolute's, and turn
// a spherical joint about all three axes at once.
//
// SPDX-License-Identifier: MIT

use crate::id::JointId;
use crate::math_functions::clamp_float;
use crate::world::World;

/// A spring and damper toward a target, solved implicitly each sub-step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointDrive {
    /// Radians for an angle, in [-pi, pi]; a length for a prismatic joint.
    pub target: f32,
    /// Force per unit of distance from the target.
    pub stiffness: f32,
    /// Force per unit of speed.
    pub damping: f32,
    /// The most force (or torque) it uses. `f32::MAX` for no end to it.
    pub max_force: f32,
    /// Take the stiffness and the damping per unit of the mass (or inertia)
    /// the joint moves, so bodies of any weight move alike.
    pub per_mass: bool,
}

/// A drive and what it has pushed with so far.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveState {
    pub drive: JointDrive,
    pub impulse: f32,
}

impl DriveState {
    /// The impulse to add along the axis: `mass` is what the axis moves, `c_dot`
    /// its speed, `c` how far it is past the target.
    pub(crate) fn solve(&mut self, mass: f32, c_dot: f32, c: f32, h: f32) -> f32 {
        let scale = if self.drive.per_mass { mass } else { 1.0 };
        let stiffness = scale * self.drive.stiffness;
        // What the spring and damper are worth as a mass over this sub-step
        let pull = self.drive.damping * scale + h * stiffness;
        if mass <= 0.0 || pull <= 0.0 {
            return -std::mem::take(&mut self.impulse);
        }
        let soft = h * pull;
        let share = mass / (mass + soft);
        let bias = stiffness / pull * c;
        let delta = -share * (soft * (c_dot + bias) + self.impulse);
        let max_impulse = h * self.drive.max_force;
        let next = clamp_float(self.impulse + delta, -max_impulse, max_impulse);
        let delta = next - self.impulse;
        self.impulse = next;
        delta
    }
}

/// Give a prismatic, revolute or spherical joint a drive, or take it away. Does
/// not wake the joint's bodies. Recordings do not hold drives.
pub fn joint_set_drive(world: &mut World, joint_id: JointId, drive: Option<JointDrive>) {
    use super::types::JointType;
    debug_assert!(!world.locked);
    let id = super::get_joint_full_id(world, joint_id);
    let sim = super::get_joint_sim(world, id);
    let state = match sim.type_ {
        JointType::Prismatic => &mut sim.prismatic_mut().drive,
        JointType::Revolute => &mut sim.revolute_mut().drive,
        JointType::Spherical => &mut sim.spherical_mut().drive,
        _ => return debug_assert!(false, "this joint has no axis to drive"),
    };
    let impulse = state.map_or(0.0, |s| s.impulse);
    *state = drive.map(|drive| DriveState { drive, impulse });
}

pub(crate) fn drive_impulse(drive: &Option<DriveState>) -> f32 {
    drive.as_ref().map_or(0.0, |d| d.impulse)
}
