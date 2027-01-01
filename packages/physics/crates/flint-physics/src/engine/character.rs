//! Walking a shape through the world: as far as it may go, along what it
//! meets, up what it may step on, down with the ground.
//!
//! The rules are Rapier's `KinematicCharacterController` (rapier3d 0.22,
//! Dimforge, Apache-2.0), step for step, over Flint's own sweeps and
//! contacts: what a game's walk was tuned to stays as it was.

use super::body::RigidBodySet;
use super::collider::{ColliderHandle, ColliderSet};
use super::distance;
use super::math::{Isometry, Real, Translation, UnitVector, Vector};
use super::query::{Contact, Queries, QueryFilter, ShapeCastHit, ShapeCastOptions};
use super::shape::Shape;

/// A length, in metres or as a share of the character's own size.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum CharacterLength {
    Relative(Real),
    Absolute(Real),
}

impl CharacterLength {
    fn eval(self, size: Real) -> Real {
        match self {
            Self::Relative(x) => size * x,
            Self::Absolute(x) => x,
        }
    }
}

/// What it may step up on without climbing.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CharacterAutostep {
    pub max_height: CharacterLength,
    /// The room there must be on top
    pub min_width: CharacterLength,
    pub include_dynamic_bodies: bool,
}

/// Something met on the way.
#[derive(Copy, Clone, Debug)]
pub struct CharacterCollision {
    pub handle: ColliderHandle,
    /// Where the character was then
    pub character_pos: Isometry<Real>,
    pub translation_applied: Vector<Real>,
    pub translation_remaining: Vector<Real>,
    pub hit: ShapeCastHit,
}

#[derive(Copy, Clone, Debug)]
pub struct KinematicCharacterController {
    pub up: UnitVector<Real>,
    /// The gap kept to everything, so nothing is ever quite touched
    pub offset: CharacterLength,
    /// Go on along what is met, not stop at it
    pub slide: bool,
    pub autostep: Option<CharacterAutostep>,
    /// Steeper than this, radians, is a wall
    pub max_slope_climb_angle: Real,
    /// Steeper than this it slides down
    pub min_slope_slide_angle: Real,
    /// How far down the ground may go and be followed
    pub snap_to_ground: Option<CharacterLength>,
    /// Pushed off a slope by this much each time it is met, so the next
    /// sweep along it isn't stopped by it
    pub normal_nudge_factor: Real,
}

impl Default for KinematicCharacterController {
    fn default() -> Self {
        Self {
            up: Vector::y_axis(),
            offset: CharacterLength::Relative(0.01),
            slide: true,
            autostep: None,
            max_slope_climb_angle: std::f32::consts::FRAC_PI_4,
            min_slope_slide_angle: std::f32::consts::FRAC_PI_4,
            snap_to_ground: Some(CharacterLength::Relative(0.2)),
            normal_nudge_factor: 1.0e-4,
        }
    }
}

/// How far a character went.
#[derive(Copy, Clone, Debug)]
pub struct EffectiveCharacterMovement {
    pub translation: Vector<Real>,
    pub grounded: bool,
    pub is_sliding_down_slope: bool,
}

/// The world a character walks in.
#[derive(Clone, Copy)]
struct Around<'a> {
    bodies: &'a RigidBodySet,
    colliders: &'a ColliderSet,
    queries: Queries<'a>,
    shape: &'a Shape,
    filter: QueryFilter<'a>,
    /// The character's size across and along its up
    across: Real,
    tall: Real,
    offset: Real,
}

impl Around<'_> {
    fn cast(
        &self,
        from: &Isometry<Real>,
        dir: &Vector<Real>,
        max: Real,
    ) -> Option<(ColliderHandle, ShapeCastHit)> {
        let options = ShapeCastOptions {
            target_distance: self.offset,
            stop_at_penetration: false,
            max_time_of_impact: max,
        };
        self.queries
            .cast_shape(self.colliders, from, dir, self.shape, options, self.filter)
    }
}

/// What moves a character standing on it.
#[derive(Default)]
struct Carried {
    friction: Vector<Real>,
}

struct HitInfo {
    normal: Vector<Real>,
    is_wall: bool,
    is_nonslip_slope: bool,
}

/// A movement against a surface, in parts: what leads away from it, across
/// it on the level, and up or down it. What leads into it is lost.
struct Parts {
    away: Vector<Real>,
    level: Vector<Real>,
    upright: Vector<Real>,
}

impl KinematicCharacterController {
    /// Move `shape` from `from` by `desired`, as far as it may, telling
    /// `met` what stops it.
    #[allow(clippy::too_many_arguments)]
    pub fn move_shape(
        &self,
        dt: Real,
        bodies: &RigidBodySet,
        colliders: &ColliderSet,
        queries: Queries,
        shape: &Shape,
        from: &Isometry<Real>,
        desired: Vector<Real>,
        filter: QueryFilter,
        mut met: impl FnMut(CharacterCollision),
    ) -> EffectiveCharacterMovement {
        let size = shape.compute_local_aabb().half_extents() * 2.0;
        let tall = size.dot(&self.up.abs());
        let around = Around {
            bodies,
            colliders,
            queries,
            shape,
            filter,
            across: (size - self.up.abs() * tall).norm(),
            tall,
            offset: self.offset.eval(tall),
        };
        let mut result = EffectiveCharacterMovement {
            translation: Vector::zeros(),
            grounded: false,
            is_sliding_down_slope: false,
        };
        let at = |translation: Vector<Real>| Translation::from(translation) * from;

        let mut remaining = desired;
        let began_grounded = self.stands(&around, from);
        let mut carried = Carried::default();
        for _ in 0..20 {
            let Some((dir, distance)) = UnitVector::try_new_and_get(remaining, 1.0e-5) else {
                break;
            };
            let Some((handle, hit)) = around.cast(&at(result.translation), &dir, distance) else {
                result.translation += remaining;
                break;
            };
            let allowed = *dir * hit.time_of_impact;
            result.translation += allowed;
            remaining -= allowed;
            met(CharacterCollision {
                handle,
                character_pos: at(result.translation),
                translation_applied: result.translation,
                translation_remaining: remaining,
                hit,
            });

            let info = self.judge(&hit);
            let here = at(result.translation);
            if !self.step_up(&around, &here, handle, &info, &mut remaining, &mut result) {
                remaining = self.along(&info, &desired, &remaining, &mut result);
            }
            let here = at(result.translation);
            result.grounded = self.ride(dt, &around, &here, &mut carried, &mut remaining);
            if !self.slide {
                break;
            }
        }
        if began_grounded {
            self.follow_ground(&around, &at(result.translation), &mut result);
        }
        result
    }

    /// Down to ground that falls away under it.
    fn follow_ground(
        &self,
        around: &Around,
        from: &Isometry<Real>,
        result: &mut EffectiveCharacterMovement,
    ) {
        let Some(snap) = self.snap_to_ground else {
            return;
        };
        if result.translation.dot(&self.up) < -1.0e-5 {
            if let Some((_, hit)) = around.cast(from, &-*self.up, snap.eval(around.tall)) {
                result.translation -= *self.up * hit.time_of_impact;
                result.grounded = true;
            }
        }
    }

    /// Give `visit` every contact within reach of the character's ground
    /// check, with the collider it is with, until it says no more.
    fn near(
        &self,
        around: &Around,
        at: &Isometry<Real>,
        mut visit: impl FnMut(ColliderHandle, &[Contact]) -> bool,
    ) {
        let reach = around.offset * 1.1;
        let bounds = around.shape.compute_aabb(at).loosened(reach);
        let mut contacts = Vec::new();
        around
            .queries
            .filtered_in(around.colliders, &bounds, &around.filter, |handle, c| {
                contacts.clear();
                let (shape, place) = (c.shape(), c.position());
                distance::contacts(shape, place, around.shape, at, reach, &mut |m| {
                    contacts.push(m)
                });
                contacts.is_empty() || visit(handle, &contacts)
            });
    }

    /// Whether a contact holds it up: its normal within 89.94° of up.
    fn holds(&self, contact: &Contact) -> bool {
        contact.normal1.dot(&self.up) >= 1.0e-3
    }

    fn stands(&self, around: &Around, at: &Isometry<Real>) -> bool {
        let mut grounded = false;
        self.near(around, at, |_, contacts| {
            grounded = contacts.iter().any(|m| self.holds(m));
            !grounded
        });
        grounded
    }

    /// Whether it stands on something, and what is left to move changed by
    /// the moving bodies it touches: pushed by them, and taken along.
    fn ride(
        &self,
        dt: Real,
        around: &Around,
        at: &Isometry<Real>,
        carried: &mut Carried,
        remaining: &mut Vector<Real>,
    ) -> bool {
        let mut grounded = false;
        self.near(around, at, |handle, contacts| {
            let before = carried.friction;
            let platform = around
                .colliders
                .get(handle)
                .and_then(|c| c.parent())
                .and_then(|p| around.bodies.get(p))
                .filter(|b| b.is_kinematic());
            for m in contacts {
                grounded |= self.holds(m);
                let Some(platform) = platform else {
                    continue;
                };
                let moves = platform.velocity_at_point(&m.point1) * dt;
                let normal = m.normal1;
                *remaining += normal * (moves.dot(&normal) - remaining.dot(&normal));
                let along = moves - normal * moves.dot(&normal);
                carried.friction.zip_apply(&along, |most, this| {
                    if this.abs() > most.abs() {
                        *most = this;
                    }
                });
            }
            *remaining += carried.friction - before;
            true
        });
        grounded
    }

    fn judge(&self, hit: &ShapeCastHit) -> HitInfo {
        let slope = self.up.angle(&hit.normal1);
        let is_ceiling = self.up.dot(&hit.normal1) < 0.0;
        HitInfo {
            normal: hit.normal1,
            is_wall: slope >= self.max_slope_climb_angle && !is_ceiling,
            is_nonslip_slope: slope <= self.min_slope_slide_angle,
        }
    }

    /// What is left of a movement along the surface it met.
    fn along(
        &self,
        hit: &HitInfo,
        desired: &Vector<Real>,
        remaining: &Vector<Real>,
        result: &mut EffectiveCharacterMovement,
    ) -> Vector<Real> {
        let (_, level) = self.split(desired);
        let meant_level = self.parts(&level, &hit.normal);
        let meant = self.parts(desired, &hit.normal);
        let left = self.parts(remaining, &hit.normal);

        // Slipping when going down it takes it along, climbing when going
        // on takes it up: done only when meant
        let meant_to_slip = self.up.dot(&meant_level.upright) < 0.0;
        let slips = self.up.dot(&left.upright) < 0.0;
        let meant_to_climb = self.up.dot(&meant.upright) > 0.0;
        let climbs = self.up.dot(&left.upright) > 0.0;

        let held = (hit.is_wall && climbs && !meant_to_climb)
            || (hit.is_nonslip_slope && slips && !meant_to_slip);
        let allowed = if held {
            left.level + left.away
        } else {
            result.is_sliding_down_slope = true;
            left.level + left.away + left.upright
        };
        allowed + hit.normal * self.normal_nudge_factor
    }

    /// A movement's part along up, and the rest.
    fn split(&self, movement: &Vector<Real>) -> (Vector<Real>, Vector<Real>) {
        let upright = *self.up * self.up.dot(movement);
        (upright, movement - upright)
    }

    fn parts(&self, movement: &Vector<Real>, normal: &Vector<Real>) -> Parts {
        let out = movement.dot(normal);
        let tangent = movement - normal * out;
        let level = normal
            .cross(&self.up)
            .try_normalize(1.0e-5)
            .unwrap_or_else(Vector::zeros);
        let level = level * tangent.dot(&level);
        Parts {
            away: normal * out.max(0.0),
            level,
            upright: tangent - level,
        }
    }

    /// Up onto what it walked into, if that is a step: low enough, with
    /// room over it and on it, and no slope too steep to stand on.
    fn step_up(
        &self,
        around: &Around,
        at: &Isometry<Real>,
        stair: ColliderHandle,
        hit: &HitInfo,
        remaining: &mut Vector<Real>,
        result: &mut EffectiveCharacterMovement,
    ) -> bool {
        let Some(autostep) = self.autostep.filter(|_| hit.is_wall) else {
            return false;
        };
        let mut around = *around;
        let min_width = autostep.min_width.eval(around.across) + around.offset;
        let max_height = autostep.max_height.eval(around.tall) + around.offset;
        if !autostep.include_dynamic_bodies {
            let body = around.colliders.get(stair).and_then(|c| c.parent());
            if body
                .and_then(|b| around.bodies.get(b))
                .is_some_and(|b| b.is_dynamic())
            {
                return false;
            }
            around.filter = around.filter.exclude_dynamic();
        }
        let (_, level) = self.split(remaining);
        let Some(on) = level.try_normalize(1.0e-5) else {
            return false;
        };
        let above = Translation::from(*self.up * max_height) * at;
        if around.cast(at, &self.up, max_height).is_some()
            || around.cast(&above, &on, min_width).is_some()
        {
            return false;
        }

        // Down onto the step from over it
        let over = Translation::from(on * min_width) * above;
        let top = around
            .cast(&over, &-*self.up, max_height)
            .map(|(_, hit)| hit);
        if let Some(top) = &top {
            // (What goes into the slope is lost)
            let on_top = |part: Vector<Real>| part - top.normal1 * part.dot(&top.normal1).min(0.0);
            let (upright, level) = self.split(remaining);
            let climbs = self.up.dot(&(on_top(upright) + on_top(level))) >= 0.0;
            if climbs && self.up.angle(&top.normal1) > self.max_slope_climb_angle {
                return false;
            }
        }
        let height = max_height - top.map_or(max_height, |top| top.time_of_impact);
        let step = *self.up * height;
        *remaining -= step;
        // On by enough that its edge doesn't catch it again
        let nudge = on * on.dot(remaining).min(min_width);
        *remaining -= nudge;
        result.translation += step + nudge;
        true
    }
}
