//! A rigid body as Flint keeps it: read and changed between steps, carried
//! into Box3D as the next one begins.

use super::arena::{Arena, Index};
use super::collider::{ColliderHandle, ColliderSet};
use super::joint::JointSet;
use super::mass::MassProperties;
use super::math::{Isometry, Matrix, Point, Real, Rotation, Translation, Vector};
use box3d_rust::id::{BodyId, NULL_BODY_ID};

/// How a body moves.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum RigidBodyType {
    /// By the forces on it.
    #[default]
    Dynamic,
    /// Never.
    Fixed,
    /// To the pose it is next given, pushing what is in its way.
    KinematicPositionBased,
    /// At the velocity it is given, pushing what is in its way.
    KinematicVelocityBased,
}

impl RigidBodyType {
    pub fn is_dynamic(self) -> bool {
        self == Self::Dynamic
    }

    pub fn is_fixed(self) -> bool {
        self == Self::Fixed
    }

    pub fn is_kinematic(self) -> bool {
        matches!(
            self,
            Self::KinematicPositionBased | Self::KinematicVelocityBased
        )
    }
}

/// Names a body for as long as it lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct RigidBodyHandle(pub(crate) Index);

/// What of a body Box3D has yet to hear.
pub(crate) mod changed {
    pub const POSE: u16 = 1;
    pub const VELOCITY: u16 = 1 << 1;
    pub const MASS: u16 = 1 << 2;
    pub const TYPE: u16 = 1 << 3;
    /// Damping, gravity, sweeping, locks, sleep
    pub const TUNING: u16 = 1 << 4;
    pub const WAKE: u16 = 1 << 5;
    pub const SLEEP: u16 = 1 << 6;
    /// A kinematic body's next pose
    pub const TARGET: u16 = 1 << 7;
    pub const COLLIDERS: u16 = 1 << 8;
    pub const ENABLED: u16 = 1 << 9;
}

#[derive(Clone, Debug)]
pub struct RigidBody {
    pos: Isometry<Real>,
    /// Where a kinematic body is to be at the end of the next step, when that
    /// isn't where it is
    next: Option<Box<Isometry<Real>>>,
    /// Where the last step that moved it began, and which step that was
    was: Isometry<Real>,
    moved_in: u32,
    linvel: Vector<Real>,
    angvel: Vector<Real>,
    kind: RigidBodyType,
    mass: MassProperties,
    /// Its mass besides its colliders', when they have some too or it isn't
    /// added up yet; with none of theirs, `mass` is all of it (`whole`)
    additional: Option<Box<MassProperties>>,
    whole: bool,
    /// The `rigidbody.mass` that is, when physics' own sync put it there
    carried: Option<Real>,
    pub(crate) colliders: Vec<ColliderHandle>,
    linear_damping: Real,
    angular_damping: Real,
    gravity_scale: Real,
    ccd: bool,
    soft_ccd: Real,
    enabled: bool,
    rotations: [bool; 3],
    can_sleep: bool,
    pub(crate) sleeping: bool,
    pub(crate) changes: u16,
    /// Already in its set's list of changed bodies
    listed: bool,
    pub(crate) id: BodyId,
}

impl RigidBody {
    fn new(kind: RigidBodyType) -> Self {
        Self {
            pos: Isometry::identity(),
            next: None,
            was: Isometry::identity(),
            moved_in: 0,
            linvel: Vector::zeros(),
            angvel: Vector::zeros(),
            kind,
            mass: MassProperties::zero(),
            additional: None,
            whole: false,
            carried: None,
            colliders: Vec::new(),
            linear_damping: 0.0,
            angular_damping: 0.0,
            gravity_scale: 1.0,
            ccd: false,
            soft_ccd: 0.0,
            enabled: true,
            rotations: [true; 3],
            can_sleep: true,
            sleeping: false,
            changes: 0,
            listed: false,
            id: NULL_BODY_ID,
        }
    }

    // ------------------------------------------------------------------
    // Where it is and how it moves
    // ------------------------------------------------------------------

    pub fn position(&self) -> &Isometry<Real> {
        &self.pos
    }

    pub fn translation(&self) -> &Vector<Real> {
        &self.pos.translation.vector
    }

    pub fn rotation(&self) -> &Rotation<Real> {
        &self.pos.rotation
    }

    /// Where a kinematic body is at the end of the next step.
    pub fn next_position(&self) -> &Isometry<Real> {
        self.next.as_deref().unwrap_or(&self.pos)
    }

    pub fn linvel(&self) -> &Vector<Real> {
        &self.linvel
    }

    pub fn angvel(&self) -> &Vector<Real> {
        &self.angvel
    }

    /// Put it there at once, through whatever is between.
    pub fn set_position(&mut self, pos: Isometry<Real>, wake: bool) {
        self.pos = pos;
        self.next = None;
        self.changes |= changed::POSE;
        self.changes &= !changed::TARGET;
        self.wake_if(wake);
    }

    pub fn set_translation(&mut self, translation: Vector<Real>, wake: bool) {
        let pos = Isometry::from_parts(Translation::from(translation), self.pos.rotation);
        self.set_position(pos, wake);
    }

    pub fn set_rotation(&mut self, rotation: Rotation<Real>, wake: bool) {
        let pos = Isometry::from_parts(self.pos.translation, rotation);
        self.set_position(pos, wake);
    }

    /// Where a position-based kinematic body is at the end of the next
    /// step: it moves there, at the speed that takes.
    pub fn set_next_kinematic_position(&mut self, pos: Isometry<Real>) {
        if self.kind.is_kinematic() {
            self.next = Some(Box::new(pos));
            self.changes |= changed::TARGET;
        }
    }

    pub fn set_linvel(&mut self, linvel: Vector<Real>, wake: bool) {
        if self.linvel != linvel {
            self.linvel = linvel;
            self.changes |= changed::VELOCITY;
            self.wake_if(wake);
        }
    }

    pub fn set_angvel(&mut self, angvel: Vector<Real>, wake: bool) {
        if self.angvel != angvel {
            self.angvel = angvel;
            self.changes |= changed::VELOCITY;
            self.wake_if(wake);
        }
    }

    /// How fast a point of it (in world space) is moving.
    pub fn velocity_at_point(&self, point: &Point<Real>) -> Vector<Real> {
        self.linvel + self.angvel.cross(&(point - self.center_of_mass()))
    }

    // ------------------------------------------------------------------
    // Pushes
    // ------------------------------------------------------------------

    /// Push its centre of mass.
    pub fn apply_impulse(&mut self, impulse: Vector<Real>, wake: bool) {
        if self.pushable(&impulse) {
            self.linvel += impulse * self.mass.inv_mass();
            self.changes |= changed::VELOCITY;
            self.wake_if(wake);
        }
    }

    /// Turn it.
    pub fn apply_torque_impulse(&mut self, impulse: Vector<Real>, wake: bool) {
        if self.pushable(&impulse) {
            self.angvel += self.world_inv_inertia() * impulse;
            self.changes |= changed::VELOCITY;
            self.wake_if(wake);
        }
    }

    /// Push it at a point (in world space).
    pub fn apply_impulse_at_point(&mut self, impulse: Vector<Real>, at: Point<Real>, wake: bool) {
        let turn = (at - self.center_of_mass()).cross(&impulse);
        self.apply_impulse(impulse, wake);
        self.apply_torque_impulse(turn, wake);
    }

    fn pushable(&self, impulse: &Vector<Real>) -> bool {
        self.kind.is_dynamic() && *impulse != Vector::zeros()
    }

    // ------------------------------------------------------------------
    // What it is
    // ------------------------------------------------------------------

    pub fn body_type(&self) -> RigidBodyType {
        self.kind
    }

    pub fn is_dynamic(&self) -> bool {
        self.kind.is_dynamic()
    }

    pub fn is_fixed(&self) -> bool {
        self.kind.is_fixed()
    }

    pub fn is_kinematic(&self) -> bool {
        self.kind.is_kinematic()
    }

    pub fn set_body_type(&mut self, kind: RigidBodyType, wake: bool) {
        if self.kind != kind {
            self.kind = kind;
            self.next = None;
            self.changes |= changed::TYPE;
            self.changes &= !changed::TARGET;
            if kind.is_fixed() {
                self.linvel = Vector::zeros();
                self.angvel = Vector::zeros();
            }
            self.wake_if(wake);
        }
    }

    /// The colliders on it.
    pub fn colliders(&self) -> &[ColliderHandle] {
        &self.colliders
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// Out of the simulation, and back into it.
    pub fn set_enabled(&mut self, enabled: bool) {
        if self.enabled != enabled {
            self.enabled = enabled;
            self.changes |= changed::ENABLED;
        }
    }

    pub fn linear_damping(&self) -> Real {
        self.linear_damping
    }

    pub fn set_linear_damping(&mut self, damping: Real) {
        self.linear_damping = damping;
        self.changes |= changed::TUNING;
    }

    pub fn angular_damping(&self) -> Real {
        self.angular_damping
    }

    pub fn set_angular_damping(&mut self, damping: Real) {
        self.angular_damping = damping;
        self.changes |= changed::TUNING;
    }

    pub fn gravity_scale(&self) -> Real {
        self.gravity_scale
    }

    pub fn set_gravity_scale(&mut self, scale: Real, wake: bool) {
        if self.gravity_scale != scale {
            self.gravity_scale = scale;
            self.changes |= changed::TUNING;
            self.wake_if(wake);
        }
    }

    /// Whether its path is swept against everything that moves too, not
    /// only against what stands still.
    pub fn is_ccd_enabled(&self) -> bool {
        self.ccd
    }

    pub fn enable_ccd(&mut self, enabled: bool) {
        self.ccd = enabled;
        self.changes |= changed::TUNING;
    }

    /// `rigidbody.soft_ccd`: how far ahead it asked to look. Anything above
    /// nothing sweeps its path, as `ccd` does: Box3D's sweep costs what the
    /// look ahead did.
    pub fn soft_ccd_prediction(&self) -> Real {
        self.soft_ccd
    }

    pub fn set_soft_ccd_prediction(&mut self, distance: Real) {
        self.soft_ccd = distance;
        self.changes |= changed::TUNING;
    }

    pub(crate) fn swept(&self) -> bool {
        self.ccd || self.soft_ccd > 0.0
    }

    /// Which of the world's axes it may turn about.
    pub fn enabled_rotations(&self) -> [bool; 3] {
        self.rotations
    }

    pub fn set_enabled_rotations(&mut self, x: bool, y: bool, z: bool, wake: bool) {
        if self.rotations != [x, y, z] {
            self.rotations = [x, y, z];
            self.changes |= changed::TUNING;
            self.wake_if(wake);
        }
    }

    // ------------------------------------------------------------------
    // Sleep
    // ------------------------------------------------------------------

    /// At rest, and left out of the steps until something wakes it.
    pub fn is_sleeping(&self) -> bool {
        self.sleeping
    }

    pub fn wake_up(&mut self) {
        self.sleeping = false;
        self.changes |= changed::WAKE;
        self.changes &= !changed::SLEEP;
    }

    fn wake_if(&mut self, wake: bool) {
        if wake {
            self.wake_up();
        }
    }

    /// Stop it where it is and leave it out of the steps.
    pub fn sleep(&mut self) {
        self.linvel = Vector::zeros();
        self.angvel = Vector::zeros();
        self.sleeping = true;
        self.changes |= changed::SLEEP;
        self.changes &= !(changed::WAKE | changed::VELOCITY);
    }

    pub(crate) fn may_sleep(&self) -> bool {
        self.can_sleep
    }

    // ------------------------------------------------------------------
    // Mass
    // ------------------------------------------------------------------

    pub fn mass(&self) -> Real {
        self.mass.mass()
    }

    /// Its whole mass, where it lies and how it is spread, in its own
    /// frame: its colliders' and what it carries besides.
    pub fn mass_properties(&self) -> &MassProperties {
        &self.mass
    }

    pub fn center_of_mass(&self) -> Point<Real> {
        self.pos * self.mass.local_com
    }

    /// What it carries besides its colliders' mass.
    pub fn additional_mass_properties(&self) -> Option<&MassProperties> {
        if self.whole {
            return Some(&self.mass);
        }
        self.additional.as_deref()
    }

    pub fn set_additional_mass_properties(&mut self, props: MassProperties, wake: bool) {
        if self.additional_mass_properties() != Some(&props) {
            self.additional = Some(Box::new(props));
            self.whole = false;
            self.carried = None;
            self.changes |= changed::MASS;
            self.wake_if(wake);
        }
    }

    /// Have it weigh `mass`, spread as `props` says: the sync's own doing,
    /// until something else sets its mass.
    pub(crate) fn carry(&mut self, mass: Real, props: MassProperties) {
        self.set_additional_mass_properties(props, true);
        self.carried = Some(mass);
    }

    /// What the last [`RigidBody::carry`] had it weigh, unless something else
    /// set its mass since.
    pub(crate) fn carried(&self) -> Option<Real> {
        self.carried
    }

    /// Add its mass up again now, not as the next step begins.
    pub fn recompute_mass_properties_from_colliders(&mut self, colliders: &ColliderSet) {
        let own = self.additional_mass_properties().copied();
        let mut total = own.unwrap_or_default();
        for c in self.colliders.iter().filter_map(|&h| colliders.get(h)) {
            if c.density() > 0.0 {
                let own = c.shape().mass_properties(c.density());
                total = total.plus(&match c.position_wrt_parent() {
                    Some(place) => own.transform_by(place),
                    None => own,
                });
            }
        }
        self.mass = total;
        self.whole = own == Some(total);
        if self.whole {
            self.additional = None;
        } else if self.additional.is_none() {
            self.additional = own.map(Box::new);
        }
        self.changes |= changed::MASS;
    }

    /// What a turning push is multiplied by, in world space: nothing about
    /// an axis it may not turn on.
    pub fn world_inv_inertia(&self) -> Matrix<Real> {
        let r = self.pos.rotation.to_rotation_matrix();
        // Worked out when asked for: few bodies are pushed in a step
        let inverse = self.mass.inertia().try_inverse();
        let mut m = r.matrix() * inverse.unwrap_or_else(Matrix::zeros) * r.matrix().transpose();
        for (axis, free) in self.rotations.iter().enumerate() {
            if !free {
                m.row_mut(axis).fill(0.0);
                m.column_mut(axis).fill(0.0);
            }
        }
        m
    }

    // ------------------------------------------------------------------
    // From a step
    // ------------------------------------------------------------------

    /// Where it was as its world's `step`th step, the last one, began.
    pub(crate) fn before(&self, step: u32) -> &Isometry<Real> {
        if self.moved_in == step {
            &self.was
        } else {
            &self.pos
        }
    }

    /// How fast the step has it going, when that isn't for it to say.
    pub(crate) fn moved_at(&mut self, linvel: Vector<Real>, angvel: Vector<Real>) {
        self.linvel = linvel;
        self.angvel = angvel;
    }

    /// Where the step, its world's `step`th, left it.
    pub(crate) fn moved(
        &mut self,
        step: u32,
        pos: Isometry<Real>,
        linvel: Vector<Real>,
        angvel: Vector<Real>,
    ) {
        if self.moved_in != step {
            self.moved_in = step;
            self.was = self.pos;
        }
        self.pos = pos;
        self.next = None;
        self.linvel = linvel;
        self.angvel = angvel;
    }
}

/// A body still to be made.
#[derive(Clone, Debug)]
pub struct RigidBodyBuilder(RigidBody);

impl RigidBodyBuilder {
    pub fn new(kind: RigidBodyType) -> Self {
        Self(RigidBody::new(kind))
    }

    pub fn dynamic() -> Self {
        Self::new(RigidBodyType::Dynamic)
    }

    pub fn fixed() -> Self {
        Self::new(RigidBodyType::Fixed)
    }

    pub fn position(mut self, pos: Isometry<Real>) -> Self {
        self.0.pos = pos;
        self
    }

    pub fn translation(self, translation: Vector<Real>) -> Self {
        let rotation = self.0.pos.rotation;
        self.position(Isometry::from_parts(
            Translation::from(translation),
            rotation,
        ))
    }

    pub fn linvel(mut self, linvel: Vector<Real>) -> Self {
        self.0.linvel = linvel;
        self
    }

    pub fn angvel(mut self, angvel: Vector<Real>) -> Self {
        self.0.angvel = angvel;
        self
    }

    pub fn linear_damping(mut self, damping: Real) -> Self {
        self.0.linear_damping = damping;
        self
    }

    pub fn angular_damping(mut self, damping: Real) -> Self {
        self.0.angular_damping = damping;
        self
    }

    pub fn gravity_scale(mut self, scale: Real) -> Self {
        self.0.gravity_scale = scale;
        self
    }

    pub fn ccd_enabled(mut self, enabled: bool) -> Self {
        self.0.ccd = enabled;
        self
    }

    pub fn soft_ccd_prediction(mut self, distance: Real) -> Self {
        self.0.soft_ccd = distance;
        self
    }

    pub fn enabled_rotations(mut self, x: bool, y: bool, z: bool) -> Self {
        self.0.rotations = [x, y, z];
        self
    }

    /// See [`RigidBody::set_additional_mass_properties`].
    pub fn additional_mass_properties(mut self, props: MassProperties) -> Self {
        self.0.set_additional_mass_properties(props, false);
        self
    }

    pub fn can_sleep(mut self, can_sleep: bool) -> Self {
        self.0.can_sleep = can_sleep;
        self
    }

    pub fn build(self) -> RigidBody {
        self.0
    }
}

/// Every body.
#[derive(Default)]
pub struct RigidBodySet {
    arena: Arena<RigidBody>,
    /// Bodies reached for changing since the last carry into Box3D
    pub(super) changed: Vec<RigidBodyHandle>,
    /// Box3D's bodies whose own are gone
    pub(super) gone: Vec<BodyId>,
}

impl RigidBodySet {
    #[allow(clippy::len_without_is_empty)]
    pub fn len(&self) -> usize {
        self.arena.len()
    }

    pub fn contains(&self, handle: RigidBodyHandle) -> bool {
        self.get(handle).is_some()
    }

    pub fn get(&self, handle: RigidBodyHandle) -> Option<&RigidBody> {
        self.arena.get(handle.0)
    }

    pub fn get_mut(&mut self, handle: RigidBodyHandle) -> Option<&mut RigidBody> {
        let body = self.arena.get_mut(handle.0)?;
        if !body.listed {
            body.listed = true;
            self.changed.push(handle);
        }
        Some(body)
    }

    /// For what the step itself says of a body, which Box3D knows.
    pub(super) fn get_told(&mut self, handle: RigidBodyHandle) -> Option<&mut RigidBody> {
        self.arena.get_mut(handle.0)
    }

    /// The bodies changed since this was last asked.
    pub(super) fn take_changed(&mut self) -> Vec<RigidBodyHandle> {
        let changed = std::mem::take(&mut self.changed);
        for &h in &changed {
            if let Some(body) = self.arena.get_mut(h.0) {
                body.listed = false;
            }
        }
        changed
    }

    /// Wake every dynamic body.
    pub(crate) fn wake_all(&mut self) {
        let dynamic: Vec<RigidBodyHandle> = self
            .iter()
            .filter(|(_, b)| b.is_dynamic())
            .map(|(h, _)| h)
            .collect();
        for handle in dynamic {
            if let Some(body) = self.get_mut(handle) {
                body.wake_up();
            }
        }
    }

    pub fn iter(&self) -> impl Iterator<Item = (RigidBodyHandle, &RigidBody)> {
        self.arena.iter().map(|(i, b)| (RigidBodyHandle(i), b))
    }

    pub(crate) fn make_room(&mut self, more: usize) {
        self.arena.make_room(more);
    }

    pub(crate) fn insert(&mut self, mut body: RigidBody) -> RigidBodyHandle {
        body.listed = true;
        body.id = NULL_BODY_ID;
        let handle = RigidBodyHandle(self.arena.insert(body));
        self.changed.push(handle);
        handle
    }

    /// Take a body out, and its colliders and joints with it.
    pub(crate) fn remove(
        &mut self,
        handle: RigidBodyHandle,
        colliders: &mut ColliderSet,
        joints: &mut JointSet,
    ) -> Option<RigidBody> {
        let attached = self.get(handle)?.colliders.clone();
        for c in attached {
            colliders.remove(c, self);
        }
        joints.remove_of_body(handle, self);
        let body = self.arena.remove(handle.0)?;
        if body.id != NULL_BODY_ID {
            self.gone.push(body.id);
        }
        Some(body)
    }
}

impl std::ops::Index<RigidBodyHandle> for RigidBodySet {
    type Output = RigidBody;

    fn index(&self, handle: RigidBodyHandle) -> &RigidBody {
        self.get(handle).expect("a body that is in the set")
    }
}

impl std::ops::IndexMut<RigidBodyHandle> for RigidBodySet {
    fn index_mut(&mut self, handle: RigidBodyHandle) -> &mut RigidBody {
        self.get_mut(handle).expect("a body that is in the set")
    }
}
