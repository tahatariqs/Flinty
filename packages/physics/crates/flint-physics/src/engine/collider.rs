//! A collider as Flint keeps it: a shape at a place on a body, and what its
//! surface is like.

use super::arena::{Arena, Index};
use super::body::{changed as body_changed, RigidBodyHandle, RigidBodySet};
use super::distance;
use super::math::{Isometry, Real, Rotation, Translation, Vector};
use super::query::{Aabb, Ray, RayIntersection};
use super::shape::{Shape, SharedShape};
use box3d_rust::id::{BodyId, ShapeId, NULL_BODY_ID, NULL_SHAPE_ID};

/// Names a collider for as long as it lives, whatever its shape becomes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ColliderHandle(pub(crate) Index);

/// How two surfaces' friction or bounce make one. Of two rules the later
/// here decides.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CombineRule {
    #[default]
    Average,
    Min,
    Multiply,
    Max,
}

impl CombineRule {
    pub(crate) fn combine(self, other: Self, a: Real, b: Real) -> Real {
        match self.max(other) {
            Self::Average => (a + b) * 0.5,
            Self::Min => a.min(b),
            Self::Multiply => a * b,
            Self::Max => a.max(b),
        }
    }

    pub(crate) fn from_bits(bits: u64) -> Self {
        match bits & 3 {
            0 => Self::Average,
            1 => Self::Min,
            2 => Self::Multiply,
            _ => Self::Max,
        }
    }
}

/// Some of the 32 collision layers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Group(u32);

impl Group {
    pub const NONE: Self = Self(0);
    pub const ALL: Self = Self(u32::MAX);
    /// The first layer, `default`
    pub const GROUP_1: Self = Self(1);

    pub const fn from_bits(bits: u32) -> Self {
        Self(bits)
    }

    pub const fn bits(self) -> u32 {
        self.0
    }
}

impl std::ops::BitOr for Group {
    type Output = Self;

    fn bitor(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
}

/// The layers a collider is on, and the ones it meets.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct InteractionGroups {
    pub memberships: Group,
    pub filter: Group,
}

impl InteractionGroups {
    pub const fn new(memberships: Group, filter: Group) -> Self {
        Self {
            memberships,
            filter,
        }
    }

    pub const fn all() -> Self {
        Self::new(Group::ALL, Group::ALL)
    }

    /// Whether the two meet: each on a layer the other's filter has.
    pub const fn test(self, other: Self) -> bool {
        self.memberships.0 & other.filter.0 != 0 && other.memberships.0 & self.filter.0 != 0
    }
}

/// What of a collider Box3D has yet to hear.
pub(crate) mod changed {
    /// Its shape or its place on its body
    pub const SHAPE: u8 = 1;
    pub const SURFACE: u8 = 1 << 1;
    /// Its layers, or whether it is a sensor
    pub const FILTER: u8 = 1 << 2;
    pub const MASS: u8 = 1 << 3;
}

#[derive(Clone, Debug)]
pub struct Collider {
    shape: SharedShape,
    pos: Isometry<Real>,
    place: Option<Box<Isometry<Real>>>,
    parent: Option<RigidBodyHandle>,
    friction: Real,
    restitution: Real,
    friction_rule: CombineRule,
    restitution_rule: CombineRule,
    groups: InteractionGroups,
    density: Real,
    sensor: bool,
    listed: bool,
    pub(crate) changes: u8,
    pub(crate) id: ShapeId,
    /// A heightfield's own fixed body: Box3D's lie along their body's axes
    /// from its origin, which this one's don't
    pub(crate) host: BodyId,
}

impl Collider {
    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    pub fn shared_shape(&self) -> &SharedShape {
        &self.shape
    }

    pub fn set_shape(&mut self, shape: SharedShape) {
        self.shape = shape;
        self.changes |= changed::SHAPE | changed::MASS;
    }

    /// Where it is, as of the last step (or its last move by hand).
    pub fn position(&self) -> &Isometry<Real> {
        &self.pos
    }

    /// Its place on its body, when it has one of its own.
    pub fn position_wrt_parent(&self) -> Option<&Isometry<Real>> {
        self.place.as_deref()
    }

    pub fn set_position_wrt_parent(&mut self, place: Isometry<Real>) {
        self.place = (place != Isometry::identity()).then(|| Box::new(place));
        self.changes |= changed::SHAPE | changed::MASS;
    }

    /// The body it is on.
    pub fn parent(&self) -> Option<RigidBodyHandle> {
        self.parent
    }

    pub fn friction(&self) -> Real {
        self.friction
    }

    pub fn set_friction(&mut self, friction: Real) {
        self.friction = friction;
        self.changes |= changed::SURFACE;
    }

    pub fn restitution(&self) -> Real {
        self.restitution
    }

    pub fn set_restitution(&mut self, restitution: Real) {
        self.restitution = restitution;
        self.changes |= changed::SURFACE;
    }

    pub fn friction_combine_rule(&self) -> CombineRule {
        self.friction_rule
    }

    pub fn set_friction_combine_rule(&mut self, rule: CombineRule) {
        self.friction_rule = rule;
        self.changes |= changed::SURFACE;
    }

    pub fn restitution_combine_rule(&self) -> CombineRule {
        self.restitution_rule
    }

    pub fn set_restitution_combine_rule(&mut self, rule: CombineRule) {
        self.restitution_rule = rule;
        self.changes |= changed::SURFACE;
    }

    pub fn collision_groups(&self) -> InteractionGroups {
        self.groups
    }

    pub fn set_collision_groups(&mut self, groups: InteractionGroups) {
        if self.groups != groups {
            self.groups = groups;
            self.changes |= changed::FILTER;
        }
    }

    /// It notices what is in it, and stops nothing.
    pub fn is_sensor(&self) -> bool {
        self.sensor
    }

    pub fn set_sensor(&mut self, sensor: bool) {
        if self.sensor != sensor {
            self.sensor = sensor;
            self.changes |= changed::FILTER;
        }
    }

    pub fn density(&self) -> Real {
        self.density
    }

    /// Its bounds where it stands.
    pub fn compute_aabb(&self) -> Aabb {
        self.shape.compute_aabb(&self.pos)
    }

    /// What a ray meets of this collider alone, whatever else is in its way
    /// ([`Queries::cast_ray_and_get_normal`](super::query::Queries::cast_ray_and_get_normal)).
    pub fn cast_ray_and_get_normal(
        &self,
        ray: &Ray,
        max: Real,
        solid: bool,
    ) -> Option<RayIntersection> {
        distance::cast_ray(&self.shape, &self.pos, ray, max, solid)
    }

    /// Its body moved.
    pub(crate) fn follow(&mut self, body: &Isometry<Real>) {
        self.pos = match &self.place {
            Some(place) => body * **place,
            None => *body,
        };
    }
}

/// A collider still to be made: a density of 1, friction 0.5, no bounce, on
/// every layer and meeting them all, until told otherwise.
#[derive(Clone, Debug)]
pub struct ColliderBuilder(Collider);

impl ColliderBuilder {
    pub fn new(shape: SharedShape) -> Self {
        Self(Collider {
            shape,
            pos: Isometry::identity(),
            place: None,
            parent: None,
            friction: 0.5,
            restitution: 0.0,
            friction_rule: CombineRule::Average,
            restitution_rule: CombineRule::Average,
            groups: InteractionGroups::all(),
            density: 1.0,
            sensor: false,
            listed: false,
            changes: 0,
            id: NULL_SHAPE_ID,
            host: NULL_BODY_ID,
        })
    }

    pub fn ball(radius: Real) -> Self {
        Self::new(SharedShape::ball(radius))
    }

    pub fn cuboid(hx: Real, hy: Real, hz: Real) -> Self {
        Self::new(SharedShape::cuboid(hx, hy, hz))
    }

    /// Its place on its body.
    pub fn position(mut self, place: Isometry<Real>) -> Self {
        self.0.set_position_wrt_parent(place);
        self
    }

    pub fn translation(self, translation: Vector<Real>) -> Self {
        self.position(Isometry::from_parts(
            Translation::from(translation),
            Rotation::identity(),
        ))
    }

    pub fn density(mut self, density: Real) -> Self {
        self.0.density = density;
        self
    }

    pub fn sensor(mut self, sensor: bool) -> Self {
        self.0.sensor = sensor;
        self
    }

    pub fn friction(mut self, friction: Real) -> Self {
        self.0.friction = friction;
        self
    }

    pub fn restitution(mut self, restitution: Real) -> Self {
        self.0.restitution = restitution;
        self
    }

    pub fn friction_combine_rule(mut self, rule: CombineRule) -> Self {
        self.0.friction_rule = rule;
        self
    }

    pub fn restitution_combine_rule(mut self, rule: CombineRule) -> Self {
        self.0.restitution_rule = rule;
        self
    }

    pub fn collision_groups(mut self, groups: InteractionGroups) -> Self {
        self.0.groups = groups;
        self
    }

    pub fn build(self) -> Collider {
        self.0
    }
}

/// Every collider.
#[derive(Default)]
pub struct ColliderSet {
    arena: Arena<Collider>,
    pub(super) changed: Vec<ColliderHandle>,
    /// Box3D's shapes whose colliders are gone, and the body a heightfield
    /// had to itself
    pub(super) gone: Vec<(ColliderHandle, ShapeId, BodyId)>,
}

impl ColliderSet {
    #[allow(clippy::len_without_is_empty)]
    pub fn len(&self) -> usize {
        self.arena.len()
    }

    pub fn contains(&self, handle: ColliderHandle) -> bool {
        self.get(handle).is_some()
    }

    pub fn get(&self, handle: ColliderHandle) -> Option<&Collider> {
        self.arena.get(handle.0)
    }

    pub fn get_mut(&mut self, handle: ColliderHandle) -> Option<&mut Collider> {
        let collider = self.arena.get_mut(handle.0)?;
        if !collider.listed {
            collider.listed = true;
            self.changed.push(handle);
        }
        Some(collider)
    }

    pub(super) fn get_told(&mut self, handle: ColliderHandle) -> Option<&mut Collider> {
        self.arena.get_mut(handle.0)
    }

    pub(super) fn take_changed(&mut self) -> Vec<ColliderHandle> {
        let changed = std::mem::take(&mut self.changed);
        for &h in &changed {
            if let Some(collider) = self.arena.get_mut(h.0) {
                collider.listed = false;
            }
        }
        changed
    }

    pub fn iter(&self) -> impl Iterator<Item = (ColliderHandle, &Collider)> {
        self.arena.iter().map(|(i, c)| (ColliderHandle(i), c))
    }

    pub(crate) fn make_room(&mut self, more: usize) {
        self.arena.make_room(more);
    }

    pub(crate) fn insert_with_parent(
        &mut self,
        mut collider: Collider,
        parent: RigidBodyHandle,
        bodies: &mut RigidBodySet,
    ) -> ColliderHandle {
        let body = &mut bodies[parent];
        collider.follow(body.position());
        collider.parent = Some(parent);
        collider.listed = true;
        collider.id = NULL_SHAPE_ID;
        collider.host = NULL_BODY_ID;
        collider.changes = changed::SHAPE;
        let handle = ColliderHandle(self.arena.insert(collider));
        if body.colliders.is_empty() {
            // Nearly every body has the one
            body.colliders.reserve_exact(1);
        }
        body.colliders.push(handle);
        body.changes |= body_changed::COLLIDERS | body_changed::MASS;
        self.changed.push(handle);
        handle
    }

    pub(crate) fn remove(&mut self, handle: ColliderHandle, bodies: &mut RigidBodySet) {
        let Some(collider) = self.arena.remove(handle.0) else {
            return;
        };
        if let Some(body) = collider.parent.and_then(|h| bodies.get_mut(h)) {
            body.colliders.retain(|c| *c != handle);
            body.changes |= body_changed::MASS | body_changed::WAKE;
        }
        if collider.id != NULL_SHAPE_ID {
            self.gone.push((handle, collider.id, collider.host));
        }
    }
}

impl std::ops::Index<ColliderHandle> for ColliderSet {
    type Output = Collider;

    fn index(&self, handle: ColliderHandle) -> &Collider {
        self.get(handle).expect("a collider that is in the set")
    }
}

impl std::ops::IndexMut<ColliderHandle> for ColliderSet {
    fn index_mut(&mut self, handle: ColliderHandle) -> &mut Collider {
        self.get_mut(handle).expect("a collider that is in the set")
    }
}
