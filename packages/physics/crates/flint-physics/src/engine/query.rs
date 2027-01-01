//! What can be asked of the world between steps: rays, sweeps, overlaps and
//! contacts, over Box3D's trees of what stands still and what moves.

use super::arena::Index;
use super::body::RigidBodyHandle;
use super::collider::{Collider, ColliderHandle, ColliderSet, Group, InteractionGroups};
use super::convert::{b_aabb, b_point, b_vec, point_of};
use super::distance;
use super::math::{Isometry, Point, Real, Vector};
use super::shape::Shape;
use super::solver::{handle_of, SENSOR_SHIFT};
use box3d_rust::dynamic_tree::{BoxCastInput, DynamicTree};
use box3d_rust::geometry::RayCastInput;
use box3d_rust::math_functions::Aabb as BAabb;
use box3d_rust::world::World;

/// A box along the world's axes (or a shape's own).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    pub mins: Point<Real>,
    pub maxs: Point<Real>,
}

impl Aabb {
    pub fn new(mins: Point<Real>, maxs: Point<Real>) -> Self {
        Self { mins, maxs }
    }

    pub(crate) fn of(a: BAabb) -> Self {
        Self::new(point_of(a.lower_bound), point_of(a.upper_bound))
    }

    pub fn center(&self) -> Point<Real> {
        nalgebra::center(&self.mins, &self.maxs)
    }

    pub fn half_extents(&self) -> Vector<Real> {
        (self.maxs - self.mins) * 0.5
    }

    pub fn merged(&self, other: &Self) -> Self {
        Self::new(self.mins.inf(&other.mins), self.maxs.sup(&other.maxs))
    }

    /// Wider by `by` on every side.
    pub fn loosened(&self, by: Real) -> Self {
        Self::new(
            self.mins - Vector::repeat(by),
            self.maxs + Vector::repeat(by),
        )
    }

    pub fn intersects(&self, other: &Self) -> bool {
        (0..3).all(|i| self.mins[i] <= other.maxs[i] && other.mins[i] <= self.maxs[i])
    }

    /// The box about this one turned and moved by `pose`.
    pub fn transform_by(&self, pose: &Isometry<Real>) -> Self {
        let centre = pose * self.center();
        let half = pose.rotation.to_rotation_matrix().matrix().abs() * self.half_extents();
        Self::new(centre - half, centre + half)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Ray {
    pub origin: Point<Real>,
    /// Distances along the ray are in lengths of this.
    pub dir: Vector<Real>,
}

impl Ray {
    pub fn new(origin: Point<Real>, dir: Vector<Real>) -> Self {
        Self { origin, dir }
    }

    pub fn point_at(&self, t: Real) -> Point<Real> {
        self.origin + self.dir * t
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RayIntersection {
    /// In lengths of the ray's direction
    pub time_of_impact: Real,
    /// Of the surface, on the side the ray came from. Zero for a ray that
    /// began inside.
    pub normal: Vector<Real>,
}

#[derive(Clone, Copy, Debug)]
pub struct ShapeCastOptions {
    pub max_time_of_impact: Real,
    /// How near is near enough to stop.
    pub target_distance: Real,
    /// Stop at once when already that near, even on the way out. Otherwise
    /// a sweep that begins touching and leaves goes on.
    pub stop_at_penetration: bool,
}

/// Where a sweep stopped, in world space.
#[derive(Clone, Copy, Debug)]
pub struct ShapeCastHit {
    /// In lengths of the sweep's velocity
    pub time_of_impact: Real,
    /// The nearest point of what was met
    pub witness1: Point<Real>,
    /// Its outward normal there
    pub normal1: Vector<Real>,
    /// It began that near
    pub penetrating: bool,
}

/// The nearest points of two shapes, in world space.
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    pub point1: Point<Real>,
    pub point2: Point<Real>,
    /// Out of the first shape, toward the second
    pub normal1: Vector<Real>,
    pub normal2: Vector<Real>,
    /// Between the two; negative for how deep they are in each other
    pub dist: Real,
}

impl Contact {
    pub(crate) fn flipped(self) -> Self {
        Self {
            point1: self.point2,
            point2: self.point1,
            normal1: self.normal2,
            normal2: self.normal1,
            dist: self.dist,
        }
    }

    pub(crate) fn placed(self, pose: &Isometry<Real>) -> Self {
        Self {
            point1: pose * self.point1,
            point2: pose * self.point2,
            normal1: pose.rotation * self.normal1,
            normal2: pose.rotation * self.normal2,
            dist: self.dist,
        }
    }
}

/// The nearest points of two shapes, when they are within `prediction` of
/// each other. Of a surface, its nearest triangle's; of two surfaces, none.
pub fn contact(
    pos1: &Isometry<Real>,
    shape1: &Shape,
    pos2: &Isometry<Real>,
    shape2: &Shape,
    prediction: Real,
) -> Option<Contact> {
    let mut nearest: Option<Contact> = None;
    distance::contacts(shape1, pos1, shape2, pos2, prediction, &mut |c| {
        if nearest.is_none_or(|n| c.dist < n.dist) {
            nearest = Some(c);
        }
    });
    nearest
}

type Predicate<'a> = &'a dyn Fn(ColliderHandle, &Collider) -> bool;

/// Which colliders a question is about.
#[derive(Clone, Copy, Default)]
pub struct QueryFilter<'a> {
    groups: Option<InteractionGroups>,
    not_collider: Option<ColliderHandle>,
    not_body: Option<RigidBodyHandle>,
    no_sensors: bool,
    /// Of Box3D's trees (fixed, kinematic, dynamic), those it leaves out
    /// from the end
    without: usize,
    predicate: Option<Predicate<'a>>,
}

impl<'a> QueryFilter<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    /// What stands still alone.
    pub fn only_fixed() -> Self {
        Self {
            without: 2,
            ..Self::default()
        }
    }

    /// Not what the simulation moves.
    pub fn exclude_dynamic(mut self) -> Self {
        self.without = self.without.max(1);
        self
    }

    pub fn groups(mut self, groups: InteractionGroups) -> Self {
        self.groups = Some(groups);
        self
    }

    pub fn exclude_collider(mut self, collider: ColliderHandle) -> Self {
        self.not_collider = Some(collider);
        self
    }

    pub fn exclude_rigid_body(mut self, body: RigidBodyHandle) -> Self {
        self.not_body = Some(body);
        self
    }

    pub fn exclude_sensors(mut self) -> Self {
        self.no_sensors = true;
        self
    }

    pub fn predicate(mut self, predicate: Predicate<'a>) -> Self {
        self.predicate = Some(predicate);
        self
    }

    /// The layers, as Box3D's trees are marked with them.
    fn mask(&self) -> u64 {
        let layers = self.groups.map_or(Group::ALL, |g| g.filter).bits() as u64;
        if self.no_sensors {
            layers
        } else {
            layers | layers << SENSOR_SHIFT
        }
    }

    fn lets(&self, handle: ColliderHandle, collider: &Collider) -> bool {
        self.not_collider != Some(handle)
            && (self.not_body.is_none() || self.not_body != collider.parent())
            && !(self.no_sensors && collider.is_sensor())
            && self
                .groups
                .is_none_or(|g| g.test(collider.collision_groups()))
            && self.predicate.is_none_or(|p| p(handle, collider))
    }
}

/// Answers questions about the world as it stood when it was last carried
/// into Box3D: after a step, or
/// [`PhysicsSystem::catch_up_queries`](crate::PhysicsSystem::catch_up_queries).
#[derive(Clone, Copy)]
pub struct Queries<'a> {
    /// What is fixed, what is kinematic and what is dynamic
    trees: &'a [DynamicTree],
    /// Whose shapes the trees' leaves name: the colliders themselves for
    /// none
    shapes: Option<&'a World>,
}

impl<'a> Queries<'a> {
    /// Box3D's trees a question goes through.
    fn trees(&self, filter: &QueryFilter) -> &[DynamicTree] {
        &self.trees[..self.trees.len().min(3 - filter.without)]
    }

    pub(super) fn of(world: &'a World) -> Self {
        Self {
            trees: &world.broad_phase.trees,
            shapes: Some(world),
        }
    }

    /// The collider a leaf is of.
    fn named(&self, leaf: u64) -> ColliderHandle {
        match self.shapes {
            Some(world) => handle_of(world, leaf as i32),
            None => ColliderHandle(Index::from_bits(leaf)),
        }
    }

    /// Each collider `filter` lets through whose box may meet `bounds`,
    /// until `visit` says no more.
    pub(crate) fn filtered_in(
        &self,
        colliders: &ColliderSet,
        bounds: &Aabb,
        filter: &QueryFilter,
        mut visit: impl FnMut(ColliderHandle, &Collider) -> bool,
    ) {
        let bounds = b_aabb(&bounds.mins, &bounds.maxs);
        let mut go_on = true;
        for tree in self.trees(filter) {
            tree.query(bounds, filter.mask(), false, |_, shape| {
                let handle = self.named(shape);
                if let Some(c) = colliders.get(handle).filter(|c| filter.lets(handle, c)) {
                    go_on = visit(handle, c);
                }
                go_on
            });
            if !go_on {
                return;
            }
        }
    }

    /// The first collider a ray meets within `max` lengths of its
    /// direction. One it begins inside is met at once when `solid`, else
    /// where the ray comes out of it.
    pub fn cast_ray_and_get_normal(
        &self,
        colliders: &ColliderSet,
        ray: &Ray,
        max: Real,
        solid: bool,
        filter: QueryFilter,
    ) -> Option<(ColliderHandle, RayIntersection)> {
        // Box3D's trees take a ray as far as it goes: one without an end
        // goes as far as the world does
        let length = ray.dir.norm();
        if !(length > 0.0 && length.is_finite()) {
            return None;
        }
        let max = max.min(WORLDS_WIDTH / length);
        let mut best: Option<(ColliderHandle, RayIntersection)> = None;
        for tree in self.trees(&filter) {
            let reach = best.map_or(max, |(_, hit)| hit.time_of_impact);
            let input = RayCastInput {
                origin: b_point(&ray.origin),
                translation: b_vec(&(ray.dir * max)),
                max_fraction: (reach / max).min(1.0),
            };
            tree.ray_cast(&input, filter.mask(), false, |input, _, shape| {
                let handle = self.named(shape);
                let Some(c) = colliders.get(handle).filter(|c| filter.lets(handle, c)) else {
                    return input.max_fraction;
                };
                let reach = input.max_fraction * max;
                match distance::cast_ray(c.shape(), c.position(), ray, reach, solid) {
                    Some(hit) => {
                        best = Some((handle, hit));
                        hit.time_of_impact / max
                    }
                    None => input.max_fraction,
                }
            });
        }
        best
    }

    /// Move `shape` from `pos` at `velocity`, and say what it first comes
    /// within `options.target_distance` of.
    #[allow(clippy::too_many_arguments)]
    pub fn cast_shape(
        &self,
        colliders: &ColliderSet,
        pos: &Isometry<Real>,
        velocity: &Vector<Real>,
        shape: &Shape,
        options: ShapeCastOptions,
        filter: QueryFilter,
    ) -> Option<(ColliderHandle, ShapeCastHit)> {
        let speed = velocity.norm();
        let max = if speed > 0.0 {
            options.max_time_of_impact.min(WORLDS_WIDTH / speed)
        } else {
            0.0
        };
        // Box3D's trees take a box as far as it goes, and a still one at
        // nothing
        let way = velocity * max;
        let bounds = shape
            .compute_aabb(pos)
            .loosened(options.target_distance + NEARLY);
        let mut options = ShapeCastOptions {
            max_time_of_impact: max,
            ..options
        };
        let mut best = None;
        for tree in self.trees(&filter) {
            let input = BoxCastInput {
                box_: b_aabb(&bounds.mins, &bounds.maxs),
                translation: b_vec(&way),
                max_fraction: share(options.max_time_of_impact, max),
            };
            tree.box_cast(&input, filter.mask(), false, |input, _, at| {
                let handle = self.named(at);
                let Some(c) = colliders.get(handle).filter(|c| filter.lets(handle, c)) else {
                    return input.max_fraction;
                };
                match distance::cast_shape(c.shape(), c.position(), shape, pos, velocity, &options)
                {
                    Some(hit) => {
                        options.max_time_of_impact = hit.time_of_impact;
                        best = Some((handle, hit));
                        share(hit.time_of_impact, max)
                    }
                    None => input.max_fraction,
                }
            });
        }
        best
    }

    /// Every collider `shape` at `pos` meets, until `visit` says no more.
    pub fn intersections_with_shape(
        &self,
        colliders: &ColliderSet,
        pos: &Isometry<Real>,
        shape: &Shape,
        filter: QueryFilter,
        mut visit: impl FnMut(ColliderHandle) -> bool,
    ) {
        let bounds = shape.compute_aabb(pos);
        self.filtered_in(colliders, &bounds, &filter, |handle, c| {
            !distance::overlap(c.shape(), c.position(), shape, pos) || visit(handle)
        });
    }

    /// Every collider whose own box may meet `bounds` (Box3D's are a
    /// little wider than a moving collider's), until `visit` says no more.
    pub fn colliders_with_aabb_intersecting_aabb(
        &self,
        colliders: &ColliderSet,
        bounds: &Aabb,
        mut visit: impl FnMut(&ColliderHandle) -> bool,
    ) {
        self.filtered_in(colliders, bounds, &QueryFilter::new(), |handle, _| {
            visit(&handle)
        });
    }
}

/// Some colliders in a tree of their own, asked about as they were when it
/// was filled, whatever has been carried into Box3D since.
pub(crate) struct Kept([DynamicTree; 1]);

impl Kept {
    pub fn new() -> Self {
        Self([DynamicTree::new(16)])
    }

    /// Only these now.
    pub fn fill<'a>(&mut self, colliders: impl Iterator<Item = (ColliderHandle, &'a Collider)>) {
        let mut tree = DynamicTree::new(16);
        for (handle, c) in colliders {
            let bounds = c.compute_aabb();
            let layers = c.collision_groups().memberships.bits() as u64;
            tree.create_proxy(
                b_aabb(&bounds.mins, &bounds.maxs),
                layers,
                handle.0.to_bits(),
            );
        }
        tree.rebuild(true);
        self.0 = [tree];
    }

    pub fn queries(&self) -> Queries<'_> {
        Queries {
            trees: &self.0,
            shapes: None,
        }
    }
}

/// How much of `whole` a part is, for a sweep that goes nowhere too.
fn share(part: Real, whole: Real) -> Real {
    if whole > 0.0 {
        (part / whole).min(1.0)
    } else {
        1.0
    }
}

/// As far as a ray without an end is followed: 100 km, where Box3D's world
/// ends.
const WORLDS_WIDTH: Real = 1.0e5;
/// What a sweep's box is widened by, for the rounding in where it goes.
const NEARLY: Real = 1.0e-3;
