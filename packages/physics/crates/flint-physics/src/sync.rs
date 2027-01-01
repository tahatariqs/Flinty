//! Synchronization between FlintWorld (TOML components) and the physics world
//!
//! Body frames are **world** rigid poses (ADR 0069): a rigidbody on a parented
//! entity is placed from `get_world_matrix`, and a dynamic body's simulated
//! pose is written back as a local transform against the parent's world
//! matrix. A body is rigid, so scale is carried by its collider (#729): the
//! entity's world scale multiplies the collider's size, offset and the
//! bounds centre (a joint's anchor stays metres, unscaled, with a warning
//! for a scaled jointed body). A uniform scale is exact for every
//! shape; a non-uniform one is exact for an unrotated box, a Y-axis capsule
//! or cylinder scaled alike in x and z, and a `mesh` or `convex`, and
//! approximated (with a warning, once) for the rest.

use crate::components;
use crate::engine::joint::{self, Joint, JointHandle, JointKind, Motor};
use crate::engine::prelude::nalgebra as na;
use crate::engine::prelude::*;
use crate::layers::{CollisionLayers, LayerMask};
use crate::world::PhysicsWorld;
use crate::ColliderMesh;
use flint_core::collision_layers::{self, LayerUse};
use flint_core::components as comp;
use flint_core::diagnostic::{codes, Diagnostic};
use flint_core::toml_util::toml_f32;
use flint_core::{
    euler_deg_to_quat, mat4_scale, mat4_to_rigid, quat_normalize, quat_rotate_vec3,
    rigid_inverse_apply, EntityId, Transform, Vec3,
};
use flint_ecs::{ComponentView, FlintWorld, WriteMark};
use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::Arc;

/// The sprite package's component (`flint_sprite::components::SPRITE`),
/// spelled here: this crate doesn't link that package (#1852).
const SPRITE: &str = "sprite";

/// What `rigidbody.body_type` may be. `kinematic` is position-based.
pub const BODY_TYPES: &[&str] = &[
    "static",
    "dynamic",
    "kinematic",
    "kinematic_position",
    "kinematic_velocity",
];

/// What `collider.shape` may be.
pub const COLLIDER_SHAPES: &[&str] = &[
    "box", "sphere", "capsule", "cylinder", "sprite", "mesh", "convex",
];

/// What `collider.friction_combine` and `restitution_combine` may be (#1763):
/// how a contact makes one coefficient from its two colliders'. The
/// higher-priority rule of the two is taken, in this order (`average`
/// lowest, `max` highest), so a ball saying `max` bounces on its own
/// restitution whatever the floor says, and two that say nothing are
/// averaged, as before.
pub const COMBINE_RULES: &[&str] = &["average", "min", "multiply", "max"];

/// The body type a [`BODY_TYPES`] name makes (static for any other).
fn body_type_of(name: &str) -> RigidBodyType {
    match name {
        "dynamic" => RigidBodyType::Dynamic,
        "kinematic" | "kinematic_position" => RigidBodyType::KinematicPositionBased,
        "kinematic_velocity" => RigidBodyType::KinematicVelocityBased,
        _ => RigidBodyType::Fixed,
    }
}

/// The `rigidbody` fields a write after the body exists changes it by
/// (#1773), in the order `BodySeen::fields` holds them.
const BODY_FIELDS: [&str; 8] = [
    "body_type",
    "mode_2d",
    "mass",
    "linear_damping",
    "angular_damping",
    "gravity_scale",
    "ccd",
    "soft_ccd",
];
const BODY_TYPE: usize = 0;
const MODE_2D: usize = 1;
const MASS: usize = 2;
const LINEAR_DAMPING: usize = 3;
const ANGULAR_DAMPING: usize = 4;
const GRAVITY_SCALE: usize = 5;
const CCD: usize = 6;
const SOFT_CCD: usize = 7;

/// The `collider` fields of how a surface meets another (#1773): read
/// again when one is written, like the layer and mask.
const SURFACE_FIELDS: [&str; 4] = [
    "friction",
    "restitution",
    "friction_combine",
    "restitution_combine",
];

/// Raw values of `fields` in a component, as written (`None`: unsaid).
fn raw_fields<const N: usize>(
    view: &ComponentView,
    fields: &[&str; N],
) -> [Option<toml::Value>; N] {
    std::array::from_fn(|i| view.raw(fields[i]).cloned())
}

/// What a body was last made or changed from, so a script's later write
/// to its `rigidbody` table is heard (#1773), as [`ColliderSeen`] hears a
/// collider's, and a write to its transform too (#1650). A step where
/// nothing of the entity was written compares its write stamp and reads
/// nothing else.
pub(crate) struct BodySeen {
    handle: RigidBodyHandle,
    /// The entity's `write_stamp` at the last look
    stamp: Option<u64>,
    /// [`BODY_FIELDS`] as written when last applied
    fields: [Option<toml::Value>; BODY_FIELDS.len()],
    /// The transform's pose when last looked at, or as `sync_from_physics`
    /// last wrote it (#1650): one that differs at a look was written by
    /// something else, a script's `set_position`, and moves a dynamic body
    pose: Option<Pose>,
    /// What `sync_from_physics` last wrote
    written: Option<Written>,
}

/// A body as `sync_from_physics` last wrote it. While the entity holds the
/// stamp of that write, what it read of the entity holds too.
#[derive(Clone, Copy, Debug)]
struct Written {
    stamp: u64,
    /// Where the body was: still there, it has nothing to write
    at: Isometry<f32>,
    /// How far a sprite's anchor lifts the body over its entity
    lift: f32,
    /// `mode_2d`
    flat: bool,
}

/// A transform's local pose as physics compares it (#1650): its position
/// and the rotation it renders with ([`Transform::effective_quat`]), to
/// the bit, so the pose `sync_from_physics` writes reads back equal.
type Pose = ([f32; 3], [f32; 4]);

/// An entity's [`Pose`], `None` with no transform.
fn pose_of(world: &FlintWorld, id: EntityId) -> Option<Pose> {
    world.get_transform(id).map(|t| {
        let p = t.position;
        ([p.x, p.y, p.z], t.effective_quat())
    })
}

/// A combine rule from its name in [`COMBINE_RULES`].
fn combine_rule(name: &str) -> CombineRule {
    match name {
        "min" => CombineRule::Min,
        "multiply" => CombineRule::Multiply,
        "max" => CombineRule::Max,
        _ => CombineRule::Average,
    }
}

/// What a scaled mesh shape is cached under: the triangles it was made
/// from (by address), whether it is a hull, whether it is `double_sided`
/// (#1767), and the bits of the scale, offset and rotation baked into its
/// points. The cache holds the triangles' `Arc` beside the shape, so the
/// address can't be freed and reused by other triangles while the entry
/// stands (#1222: a runtime mesh uploaded again would otherwise be able to
/// find the old hull).
type MeshShapeKey = (usize, bool, bool, [u32; 9]);

/// A `mesh` collider's triangles as a shape (#1767). Vertices at one point
/// are merged, so neighbouring triangles find each other, and triangles
/// with two corners at one point are dropped (a lathed bowl's pole ring let
/// a ball through). One-sided, a contact's normal is held to what the
/// neighbouring faces allow, so a ball rolling across a triangle edge is not
/// knocked back by it, and a face meets things only from its front
/// (counter-clockwise, as drawn).
fn surface_shape(
    points: &[Point<f32>],
    triangles: &[[u32; 3]],
    double_sided: bool,
) -> Option<SharedShape> {
    if double_sided {
        SharedShape::sheet(points, triangles)
    } else {
        SharedShape::solid_surface(points, triangles)
    }
}

/// What a collider was last made from, so a script's later change to its
/// `layer`, `mask` or scale is heard (#1221). A step where nothing changed
/// compares the entity's write stamp, and its ancestors', with these and
/// reads nothing else; one where something was written compares the raw
/// TOML values, and resolves layer names or remakes the shape only for
/// what moved. One per collider: the pass walks these, not
/// `collider_map`, so it looks nothing up to find them.
pub(crate) struct ColliderSeen {
    handle: ColliderHandle,
    /// The entity's `write_stamp` at the last look (`None`: never looked)
    stamp: Option<u64>,
    /// `collider.layer` and `collider.mask` as written when the groups
    /// were last set (`None`: unsaid)
    layer: Option<toml::Value>,
    mask: Option<toml::Value>,
    /// [`SURFACE_FIELDS`] as written when last set (#1773); `None` for a
    /// host's trimesh, whose friction is the host's
    surface: Option<[Option<toml::Value>; SURFACE_FIELDS.len()]>,
    /// `None` for a host's trimesh (terrain, a spline), whose shape is
    /// the host's, not the collider table's
    scale: Option<ScaleSeen>,
}

impl ColliderSeen {
    /// A collider on no layer and every mask, (GROUP_1, ALL), as a host's
    /// trimesh goes in, its shape not the collider table's.
    fn new(handle: ColliderHandle) -> Self {
        Self {
            handle,
            stamp: None,
            layer: None,
            mask: None,
            surface: None,
            scale: None,
        }
    }
}

/// The scale a collider's shape was made at, and the `transform.scale`
/// of its entity and each ancestor (nearest first) when that was last
/// checked. Only a change to one of those (or to the chain) asks for the
/// world scale again; the shape is remade only when that moved past a
/// part in a thousand from the scale it was made at.
pub(crate) struct ScaleSeen {
    built: [f32; 3],
    chain: Vec<ChainLink>,
}

/// One entity up a collider's chain: its stamp and its `transform.scale`
/// as written when last looked at.
pub(crate) struct ChainLink {
    id: EntityId,
    stamp: u64,
    scale: Option<toml::Value>,
}

/// Counts of the work `update_colliders` does past comparing (#1221).
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct ColliderRereads {
    /// Colliders whose entity, or an ancestor, was written: their fields
    /// compared (a dynamic body's own pose write-back is not counted)
    pub looks: usize,
    /// `layer` or `mask` written, so the groups were resolved again
    pub groups: usize,
    /// A `transform.scale` up the chain written, so the world scale was
    /// asked for
    pub scales: usize,
    /// Shapes remade: the world scale moved past the tolerance
    pub shapes: usize,
    /// A friction, restitution or combine rule written, so set again
    /// (#1773)
    pub surfaces: usize,
    /// Bodies whose `rigidbody` fields were written, so set again (#1773)
    pub bodies: usize,
    /// Dynamic bodies moved to where a script put their transform (#1650)
    pub placed: usize,
}

/// A cached mesh shape and the triangles it was made from.
type MeshShapeEntry = (Arc<ColliderMesh>, Option<SharedShape>);

/// Whether a `mesh` or `convex` collider takes its triangles from a mesh
/// the game uploads at runtime (`model.runtime = true` and no
/// `collider.model`), which no file or spec gives before the body is made.
/// A `convex` collider's own points (#1988), in the entity's space: `None`
/// when it writes none, so it takes a model's triangles as before. An entry
/// that isn't three numbers is left out.
pub(crate) fn inline_points(col: &ComponentView) -> Option<Vec<[f32; 3]>> {
    let points = col.raw("points")?.as_array()?;
    if points.is_empty() {
        return None;
    }
    let number = |v: &toml::Value| flint_core::toml_util::toml_f32(v);
    Some(
        points
            .iter()
            .filter_map(|p| {
                let p = p.as_array()?;
                match p.as_slice() {
                    [x, y, z] => Some([number(x)?, number(y)?, number(z)?]),
                    _ => None,
                }
            })
            .collect(),
    )
}

/// The hull of `points`, turned by `collider.rotation`, moved by
/// `collider.offset` and stretched by the world scale, as a model's
/// points are (`mesh_shape`). `None` when they make none.
fn points_hull(points: &[[f32; 3]], col: &ComponentView, scale: [f32; 3]) -> Option<SharedShape> {
    if points.len() < 4 {
        return None;
    }
    let offset = col.vec3("offset", [0.0; 3]);
    let rotation = col.vec3("rotation", [0.0; 3]);
    let q = euler_deg_to_quat(rotation[0], rotation[1], rotation[2]);
    let placed: Vec<Point<f32>> = points
        .iter()
        .map(|p| {
            let r = quat_rotate_vec3(&q, *p);
            point![
                (r[0] + offset[0]) * scale[0],
                (r[1] + offset[1]) * scale[1],
                (r[2] + offset[2]) * scale[2]
            ]
        })
        .collect();
    SharedShape::convex_hull(&placed)
}

pub(crate) fn waits_for_runtime_mesh(
    world: &FlintWorld,
    entity_id: EntityId,
    col: &ComponentView,
) -> bool {
    col.opt_str("model").is_none() && world.view(entity_id, comp::MODEL).bool("runtime", false)
}

/// What `joint.type` may be (`slider` is prismatic, `ball` spherical).
pub const JOINT_TYPES: &[&str] = &["hinge", "prismatic", "slider", "spherical", "ball", "fixed"];

/// Bridges Flint's dynamic components with the physics world's body and collider sets
#[derive(Default)]
pub struct PhysicsSync {
    /// EntityId -> RigidBodyHandle mapping
    pub(crate) body_map: HashMap<EntityId, RigidBodyHandle>,
    /// EntityId -> ColliderHandle mapping
    pub(crate) collider_map: HashMap<EntityId, ColliderHandle>,
    /// ColliderHandle -> EntityId, the reverse of `collider_map`, so a
    /// contact or a ray hit finds its entity without a scan (#729)
    pub(crate) collider_entity: HashMap<ColliderHandle, EntityId>,
    /// The layer names `collider.layer` and `collider.mask` are read
    /// against (the project's, `[project.physics] layers`). Kept across
    /// scene transitions.
    pub(crate) layers: CollisionLayers,
    /// Triangles a host handed over for `mesh` and `convex` colliders, by
    /// entity (the player reads them from each entity's model)
    pub(crate) meshes: HashMap<EntityId, Arc<ColliderMesh>>,
    /// Shapes made from those triangles, so a hundred crates of one model
    /// and one scale share one hull
    mesh_shapes: HashMap<MeshShapeKey, MeshShapeEntry>,
    /// Entities whose triangles were handed over after their body was
    /// made (a procgen model finished late, a runtime mesh uploaded or
    /// replaced, #1222): their collider is made again at the next sync
    reshape_pending: Vec<EntityId>,
    /// Entities whose triangles a host said are coming: a box of `size`
    /// until then, with no warning
    mesh_coming: HashSet<EntityId>,
    /// Entities already warned about a shape a scale or a body type changed
    shape_warned: HashSet<EntityId>,
    /// Jointed entities already warned that their anchor ignores their scale
    joint_scale_warned: HashSet<EntityId>,
    /// What each collider was made from (#1221), for `update_colliders`
    pub(crate) seen: HashMap<EntityId, ColliderSeen>,
    /// What each body was made from (#1773), for `update_bodies`
    pub(crate) bodies_seen: HashMap<EntityId, BodySeen>,
    /// How often `update_colliders` went past its compares, for tests and
    /// the bench: a quiet step adds nothing
    pub(crate) rereads: ColliderRereads,
    /// Trimeshes registered by a host (terrain, splines) whose entity's
    /// `collider` layer is read at the next sync, when the world is at hand
    trimesh_pending: Vec<EntityId>,
    /// Track which entities we've already synced
    pub(crate) synced_entities: HashSet<EntityId>,
    /// Where each pass over the bodies and colliders last read the
    /// world's writes (#1839): a pass visits only the entities written
    /// since, so a forest standing still costs it nothing
    marks: Marks,
    /// Bodies with entities under them that `sync_from_physics` posed since
    /// `marks.colliders`, which doesn't count its writes
    posed: Vec<EntityId>,
    /// Entities `remove_entity` took out, which may still hold a
    /// `rigidbody`: the next `sync_to_physics` looks at them again, as its
    /// walk of every body did
    pub(crate) recheck: BTreeSet<EntityId>,
    /// The dynamic bodies and the kinematic ones, by entity: what
    /// `sync_from_physics` and `update_kinematic_bodies` walk (#1839), so
    /// static bodies cost them nothing. Kept wherever physics makes a body
    /// or sets its type (`file_body`)
    pub(crate) dynamic_bodies: HashSet<EntityId>,
    pub(crate) kinematic_bodies: HashSet<EntityId>,
    /// Jointed entity -> its impulse joint (the entity is always `body2`)
    pub(crate) joint_map: HashMap<EntityId, JointHandle>,
    /// Last motor/limit parameters put on its joint, per jointed entity
    pub(crate) joint_cache: HashMap<EntityId, JointParams>,
    /// Entities already warned about (non-unit scale, unresolved joint parent)
    warned: HashSet<EntityId>,
    /// Jointed bodies already reported for a non-finite pose (one warning each).
    nan_warned: HashSet<RigidBodyHandle>,
    /// Entities seen with a `collider` and no `rigidbody` on the last pass.
    /// One still alone on the next pass is reported (`lone_reported`): a
    /// script that adds the two a step apart is not told off in between.
    lone_colliders: HashSet<EntityId>,
    lone_reported: HashSet<EntityId>,
    /// Pose of every kinematic body at the first fixed step of the current
    /// frame; the scripted target is reached by interpolating from here across
    /// the frame's steps (see `update_kinematic_bodies`)
    kin_frame_start: HashMap<RigidBodyHandle, Isometry<f32>>,
    /// Kinematic bodies a controller moves itself (`PhysicsSystem::drive`,
    /// #1618): their next pose is never read from the transform
    pub(crate) driven: HashSet<EntityId>,
    /// Dynamic bodies a package draws itself between steps
    /// (`PhysicsSystem::draw_itself`, #2303): a write to their transform
    /// never moves the body (#1650), and they get no drawn offset (#1683)
    pub(crate) draw_themselves: HashSet<EntityId>,
    /// The mass physics put on each body with a collider (#1762):
    /// `rigidbody.mass` and the properties it set from the collider's
    /// shape. A remade shape sets them again, unless something else (the
    /// vehicle) has set the body's own since.
    pub(crate) carried: HashMap<EntityId, Carried>,
}

/// Where each of the step's passes last read the world's writes (#1839).
#[derive(Default)]
struct Marks {
    new_bodies: WriteMark,
    bodies: WriteMark,
    colliders: WriteMark,
    gone: WriteMark,
}

impl Marks {
    fn all(&mut self) -> [&mut WriteMark; 4] {
        [
            &mut self.new_bodies,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.gone,
        ]
    }
}

/// The entities written since `mark`, each once and in id order, with
/// `mark` moved to now: `None` when the world's log doesn't reach back to
/// it (the first pass, another world, more writes than the log holds), and
/// the caller walks everything, as every pass did before #1839.
fn written_since(world: &FlintWorld, mark: &mut WriteMark) -> Option<Vec<EntityId>> {
    let ids = world.written_since(*mark).map(|ids| {
        let mut ids: Vec<EntityId> = ids.collect();
        ids.sort_unstable();
        ids.dedup();
        ids
    });
    *mark = world.write_mark();
    ids
}

impl PhysicsSync {
    /// The entities despawned since the last look that physics holds a
    /// body, collider or joint of, in id order (#2347): a script's
    /// `despawn_entity` reaches no host, so the step finds them among the
    /// world's writes (a despawn is one). When the log doesn't reach back,
    /// every body and joint whose entity is gone; a host's own collider is
    /// left to its host then, as its id may name no entity.
    pub(crate) fn despawned(&mut self, world: &FlintWorld) -> Vec<EntityId> {
        let gone = |id: &EntityId| !world.contains(*id);
        match written_since(world, &mut self.marks.gone) {
            Some(ids) => ids
                .into_iter()
                .filter(gone)
                .filter(|id| {
                    self.body_map.contains_key(id)
                        || self.collider_map.contains_key(id)
                        || self.joint_map.contains_key(id)
                })
                .collect(),
            None => {
                let mut ids: Vec<EntityId> = self
                    .body_map
                    .keys()
                    .chain(self.joint_map.keys())
                    .copied()
                    .filter(gone)
                    .collect();
                ids.sort_unstable();
                ids.dedup();
                ids
            }
        }
    }
}

/// A body's `rigidbody.mass` as physics set it on the body (#1762)
#[derive(Clone, Copy, Debug)]
pub(crate) struct Carried {
    mass: f32,
    props: MassProperties,
}

impl PhysicsSync {
    pub fn new() -> Self {
        Self::default()
    }

    /// Clear all sync state for a scene transition. The layers are the
    /// project's and stay.
    pub fn clear(&mut self) {
        self.body_map.clear();
        self.collider_map.clear();
        self.collider_entity.clear();
        self.seen.clear();
        self.bodies_seen.clear();
        self.meshes.clear();
        self.mesh_shapes.clear();
        self.reshape_pending.clear();
        self.mesh_coming.clear();
        self.shape_warned.clear();
        self.joint_scale_warned.clear();
        self.trimesh_pending.clear();
        self.synced_entities.clear();
        self.marks = Marks::default();
        self.posed.clear();
        self.recheck.clear();
        self.dynamic_bodies.clear();
        self.kinematic_bodies.clear();
        self.joint_map.clear();
        self.joint_cache.clear();
        self.warned.clear();
        self.nan_warned.clear();
        self.lone_colliders.clear();
        self.lone_reported.clear();
        self.kin_frame_start.clear();
        self.driven.clear();
        self.draw_themselves.clear();
        self.carried.clear();
    }

    /// Push Flint entities with rigidbody/collider components into the physics world
    pub fn sync_to_physics(&mut self, world: &FlintWorld, physics: &mut PhysicsWorld) {
        // Entities with a rigidbody and no body yet: a body comes with a
        // write (the component's), so only the entities written since the
        // last pass are looked at, in id order as the walk of all of them
        // met them (#688)
        let fresh = written_since(world, &mut self.marks.new_bodies);
        let with_body = world.entities_with_component(components::RIGIDBODY);
        let recheck = std::mem::take(&mut self.recheck);
        let candidates: Vec<EntityId> = match &fresh {
            Some(ids) => {
                let mut ids: Vec<EntityId> = ids
                    .iter()
                    .chain(&recheck)
                    .copied()
                    .filter(|id| with_body.contains(id))
                    .collect();
                ids.sort_unstable();
                ids.dedup();
                ids
            }
            None => with_body.iter().copied().collect(),
        };
        for entity_id in candidates {
            if self.synced_entities.contains(&entity_id) {
                continue;
            }

            let components = match world.get_components(entity_id) {
                Some(c) => c,
                None => continue,
            };

            // Need at least a rigidbody component to create a physics body
            let rb = world.view(entity_id, components::RIGIDBODY);
            if !rb.exists() {
                continue;
            }

            // Build rigid body. An unknown `body_type` is reported and the
            // body is static, the default: it used to be static in silence.
            let body_type = rb.choice("body_type", BODY_TYPES, "static");

            let builder = RigidBodyBuilder::new(body_type_of(body_type));

            let mass = body_mass(world, entity_id, &rb);
            let linear_damping = rb.f32("linear_damping", 0.0);
            let angular_damping = rb.f32("angular_damping", 0.0);
            let gravity_scale = rb.f32("gravity_scale", 1.0);
            let mode_2d = rb.bool("mode_2d", false);
            // Continuous collision detection (#1765): a body moving further
            // than a thin collider's thickness in one step goes through it
            // unless its path is swept. Box3D sweeps every moving body
            // against what is fixed; `ccd` and `soft_ccd` both sweep this
            // one against what moves too.
            let ccd = rb.bool("ccd", false);
            let soft_ccd = rb.f32("soft_ccd", 0.0).max(0.0);

            // World rigid pose (parent chain applied), sprite lift, 2D clamp
            let iso = self.body_world_pose(world, entity_id, mode_2d);

            // `rigidbody.mass` is the body's whole mass (#1762). A body with
            // a collider takes it in the collider's shape (`carry_mass`,
            // below); one with none, as a 0.2 m solid sphere, so it has the
            // angular inertia a joint or a motor needs to turn it.
            let builder = if components.get(components::COLLIDER).is_none() {
                builder.additional_mass_properties(sphere_mass(Vector::zeros(), mass))
            } else {
                builder
            };
            let mut builder = builder
                .position(iso)
                .linear_damping(linear_damping)
                .angular_damping(angular_damping)
                .gravity_scale(gravity_scale)
                .ccd_enabled(ccd)
                .soft_ccd_prediction(soft_ccd);

            if mode_2d && body_type == "dynamic" {
                builder = builder.enabled_rotations(false, false, true);
            }

            let body = builder.build();
            self.file_body(entity_id, body.body_type());

            let body_handle = physics.insert_rigid_body(body);
            self.body_map.insert(entity_id, body_handle);
            self.bodies_seen.insert(
                entity_id,
                BodySeen {
                    handle: body_handle,
                    stamp: world.write_stamp(entity_id),
                    fields: raw_fields(&rb, &BODY_FIELDS),
                    pose: pose_of(world, entity_id),
                    written: None,
                },
            );

            // Build collider if present
            let col = world.view(entity_id, components::COLLIDER);
            if col.exists() {
                let (collider, scale) =
                    self.make_collider(world, entity_id, &col, mode_2d, body_type);
                let col_handle = physics.insert_collider_with_parent(collider, body_handle);
                self.insert_collider(entity_id, col_handle);
                self.watch(world, entity_id, &col, col_handle, scale);
                self.carry_mass(physics, entity_id, body_handle, col_handle, mass);
            }

            self.synced_entities.insert(entity_id);
        }

        // Triangles that came after their body: the collider again, on the
        // same body, from them
        for entity_id in std::mem::take(&mut self.reshape_pending) {
            self.reshape(world, physics, entity_id);
        }

        // A host's trimesh (terrain, a spline) takes its entity's
        // `collider.layer` and `mask` too, when it has a collider table
        for entity_id in std::mem::take(&mut self.trimesh_pending) {
            let col = world.view(entity_id, components::COLLIDER);
            if !col.exists() {
                continue;
            }
            let groups = self.groups_of(&col);
            if let Some(c) = self
                .collider_map
                .get(&entity_id)
                .and_then(|h| physics.collider_set.get_mut(*h))
            {
                c.set_collision_groups(groups);
            }
            if let Some(seen) = self.seen.get_mut(&entity_id) {
                seen.layer = col.raw("layer").cloned();
                seen.mask = col.raw("mask").cloned();
            }
        }

        self.report_lone_colliders(world, fresh.as_deref());
    }

    /// Keep an entity's body in the set of its type (#1839): the dynamic
    /// and kinematic bodies are what the per-step passes walk.
    pub(crate) fn file_body(&mut self, entity_id: EntityId, body_type: RigidBodyType) {
        self.dynamic_bodies.remove(&entity_id);
        self.kinematic_bodies.remove(&entity_id);
        if body_type.is_dynamic() {
            self.dynamic_bodies.insert(entity_id);
        } else if body_type.is_kinematic() {
            self.kinematic_bodies.insert(entity_id);
        }
    }

    /// Forget an entity's body's type (#1839).
    pub(crate) fn unfile_body(&mut self, entity_id: EntityId) {
        self.dynamic_bodies.remove(&entity_id);
        self.kinematic_bodies.remove(&entity_id);
    }

    /// An entity's collider from its `collider` table, at its world scale,
    /// for a body of `body_type`, and that scale.
    fn make_collider(
        &mut self,
        world: &FlintWorld,
        entity_id: EntityId,
        col: &ComponentView,
        mode_2d: bool,
        body_type: &str,
    ) -> (Collider, [f32; 3]) {
        let scale = world_scale(world, entity_id);
        let (collider_shape, local) =
            self.collider_shape(world, entity_id, col, scale, mode_2d, body_type);

        let is_sensor = col.bool("is_sensor", false);
        let friction = col.f32("friction", 0.5);
        let restitution = col.f32("restitution", 0.0);
        let friction_combine = col.choice("friction_combine", COMBINE_RULES, "average");
        let restitution_combine = col.choice("restitution_combine", COMBINE_RULES, "average");

        // A collider carries no mass: its body carries `rigidbody.mass`
        // in the collider's shape (`carry_mass`, #1762)
        let mut builder = ColliderBuilder::new(collider_shape)
            .density(0.0)
            .sensor(is_sensor)
            .friction(friction)
            .restitution(restitution)
            .friction_combine_rule(combine_rule(friction_combine))
            .restitution_combine_rule(combine_rule(restitution_combine))
            .collision_groups(self.groups_of(col));

        if let Some(local) = local {
            builder = builder.position(local);
        }
        (builder.build(), scale)
    }

    /// Put `mass` on the body in its collider's shape and place (#1762):
    /// the shape's centre and inertia at that mass, so a body weighs
    /// `rigidbody.mass` whatever its collider's size. The collider itself
    /// carries none (`make_collider`), and a package that sets the body's
    /// mass properties itself (the vehicle) replaces these outright.
    fn carry_mass(
        &mut self,
        physics: &mut PhysicsWorld,
        entity_id: EntityId,
        body_handle: RigidBodyHandle,
        col_handle: ColliderHandle,
        mass: f32,
    ) {
        let Some(collider) = physics.collider_set.get(col_handle) else {
            return;
        };
        let props = mass_in_shape(collider, mass);
        if let Some(body) = physics.rigid_body_set.get_mut(body_handle) {
            body.set_additional_mass_properties(props, true);
            // Now, not at the next step, so a reader before it sees the mass
            body.recompute_mass_properties_from_colliders(&physics.collider_set);
        }
        self.carried.insert(entity_id, Carried { mass, props });
    }

    /// `carry_mass` again for a remade shape, unless the body's mass
    /// properties are no longer the ones physics set: a package's own
    /// (the vehicle's) stay.
    fn recarry_mass(
        &mut self,
        physics: &mut PhysicsWorld,
        entity_id: EntityId,
        body_handle: RigidBodyHandle,
        col_handle: ColliderHandle,
    ) {
        let Some(&Carried { mass, props }) = self.carried.get(&entity_id) else {
            return;
        };
        let ours = physics
            .rigid_body_set
            .get(body_handle)
            .and_then(|b| b.additional_mass_properties())
            == Some(&props);
        if ours {
            self.carry_mass(physics, entity_id, body_handle, col_handle, mass);
        }
    }

    /// Remember what a collider made from its table was made from (#1221),
    /// so `update_colliders` hears a later change to it.
    fn watch(
        &mut self,
        world: &FlintWorld,
        entity_id: EntityId,
        col: &ComponentView,
        handle: ColliderHandle,
        scale: [f32; 3],
    ) {
        self.seen.insert(
            entity_id,
            ColliderSeen {
                handle,
                stamp: world.write_stamp(entity_id),
                layer: col.raw("layer").cloned(),
                mask: col.raw("mask").cloned(),
                surface: Some(raw_fields(col, &SURFACE_FIELDS)),
                scale: Some(ScaleSeen {
                    built: scale,
                    chain: scale_chain(world, entity_id),
                }),
            },
        );
    }

    /// Make an entity's collider again on its body, from the triangles
    /// handed over since (#1222). An entity with no body, or no collider
    /// table, is left as it is.
    fn reshape(&mut self, world: &FlintWorld, physics: &mut PhysicsWorld, entity_id: EntityId) {
        let Some(&body_handle) = self.body_map.get(&entity_id) else {
            return;
        };
        let col = world.view(entity_id, components::COLLIDER);
        if !col.exists() {
            return;
        }
        let rb = world.view(entity_id, components::RIGIDBODY);
        let body_type = rb.choice("body_type", BODY_TYPES, "static");
        let mode_2d = rb.bool("mode_2d", false);
        let (collider, scale) = self.make_collider(world, entity_id, &col, mode_2d, body_type);
        if let Some(old) = self.remove_collider(entity_id) {
            physics.remove_collider(old);
        }
        let handle = physics.insert_collider_with_parent(collider, body_handle);
        self.insert_collider(entity_id, handle);
        self.watch(world, entity_id, &col, handle, scale);
        self.recarry_mass(physics, entity_id, body_handle, handle);
        tracing::debug!(target: "load", kind = "collider",
            "Collider of {} made again",
            world.get_name(entity_id).unwrap_or("?")
        );
    }

    /// Remember an entity's collider both ways.
    pub(crate) fn insert_collider(&mut self, entity_id: EntityId, handle: ColliderHandle) {
        if let Some(old) = self.collider_map.insert(entity_id, handle) {
            self.collider_entity.remove(&old);
        }
        self.collider_entity.insert(handle, entity_id);
        self.seen.insert(entity_id, ColliderSeen::new(handle));
    }

    /// Forget an entity's collider both ways, returning its handle.
    pub(crate) fn remove_collider(&mut self, entity_id: EntityId) -> Option<ColliderHandle> {
        let handle = self.collider_map.remove(&entity_id)?;
        self.collider_entity.remove(&handle);
        self.seen.remove(&entity_id);
        Some(handle)
    }

    /// The entity a collider belongs to.
    pub(crate) fn entity_of(&self, handle: ColliderHandle) -> Option<EntityId> {
        self.collider_entity.get(&handle).copied()
    }

    /// The layer a collider is on and the layers it meets, from
    /// `collider.layer` (one name, `default` when unsaid) and
    /// `collider.mask` (a list of names, every layer when unsaid). A name
    /// that is no layer is reported once and left out (a mask) or read as
    /// `default` (the layer), in the words `flint check` says it in before
    /// the game runs (`flint_core::collision_layers::unknown_layer`, #1220).
    pub(crate) fn groups_of(&self, col: &ComponentView) -> InteractionGroups {
        groups_in(&self.layers, col)
    }

    /// A collider's shape at the entity's world `scale`, and its pose on
    /// the body (bounds centre plus `collider.offset`, scaled, turned by
    /// `collider.rotation`; `None` when identity). `mesh` and `convex` bake
    /// the pose and the scale into their points, so they have none.
    fn collider_shape(
        &mut self,
        world: &FlintWorld,
        entity_id: EntityId,
        col: &ComponentView,
        scale: [f32; 3],
        mode_2d: bool,
        body_type: &str,
    ) -> (SharedShape, Option<Isometry<f32>>) {
        let shape_str = col.choice("shape", COLLIDER_SHAPES, "box");
        // A hull written out point by point (#1988: a terrain's rock
        // pieces), needing no model
        if shape_str == "convex" {
            if let Some(points) = inline_points(col) {
                if let Some(shape) = points_hull(&points, col, scale) {
                    return (shape, None);
                }
                col.report("points", || {
                    Diagnostic::warning(
                        codes::NEEDS_COMPONENT,
                        format!(
                            "a `convex` collider's {} points make no hull, so it is a box of `size`",
                            points.len()
                        ),
                    )
                    .hint("a hull needs four points that are not on one plane")
                });
            }
        }
        if matches!(shape_str, "mesh" | "convex") {
            if let Some(shape) = self.mesh_shape(world, entity_id, col, shape_str, scale, body_type)
            {
                return (shape, None);
            }
            // No triangles (reported): a box of `size`, as before #729
        }

        let [sx, sy, sz] = col.vec3("size", [1.0, 1.0, 1.0]);
        let [kx, ky, kz] = scale;
        let rotation = col.vec3("rotation", [0.0; 3]);
        let unrotated = rotation.iter().all(|c| c.abs() <= f32::EPSILON);
        let uniform = is_uniform(scale);
        let round = kx.max(kz);
        // Whether the shape takes the scale exactly; an approximation is
        // warned about once below.
        let (shape, exact, took): (SharedShape, bool, &str) = match shape_str {
            "sphere" => {
                let r = sx * 0.5 * kx.max(ky).max(kz);
                (SharedShape::ball(r), uniform, "the largest axis")
            }
            "capsule" => {
                let radius = sx * 0.5 * round;
                let half_height = sy * 0.5 * ky - radius;
                (
                    SharedShape::capsule_y(half_height.max(0.01), radius),
                    uniform || (unrotated && close(kx, kz)),
                    "the larger of x and z for its radius",
                )
            }
            // Y-axis cylinder: size = [diameter, height, _]. Use
            // `collider.rotation` to lay it on its side for a wheel.
            "cylinder" => (
                SharedShape::cylinder((sy * 0.5 * ky).max(0.01), sx * 0.5 * round),
                uniform || (unrotated && close(kx, kz)),
                "the larger of x and z for its radius",
            ),
            "sprite" => {
                // Auto-size from sprite component dimensions
                let sprite = world.view(entity_id, SPRITE);
                let sw = sprite.f32("width", 1.0);
                let sh = sprite.f32("height", 1.0);
                (
                    SharedShape::cuboid(sw * 0.5 * kx, sh * 0.5 * ky, 0.1),
                    uniform || unrotated,
                    "its axes as they lie before `collider.rotation`",
                )
            }
            _ => {
                // "box" — half-extents
                let hz = if mode_2d { 0.1 } else { sz * 0.5 * kz };
                (
                    SharedShape::cuboid(sx * 0.5 * kx, sy * 0.5 * ky, hz),
                    uniform || unrotated,
                    "its axes as they lie before `collider.rotation`",
                )
            }
        };
        if !exact && self.shape_warned.insert(entity_id) {
            tracing::warn!(
                "physics: entity {:?} has non-uniform world scale [{:.3}, {:.3}, {:.3}]; its {shape_str} collider can't stretch that way and is scaled by {took}. An unrotated box, or a `mesh` or `convex`, stretches exactly",
                world.get_name(entity_id).unwrap_or("?"),
                kx,
                ky,
                kz
            );
        }

        let local = collider_local_isometry(&world.view(entity_id, comp::BOUNDS), col, scale);
        (shape, local)
    }

    /// A `mesh` or `convex` shape from the triangles handed over for the
    /// entity, its points turned by `collider.rotation`, moved by
    /// `collider.offset` and stretched by the world scale. `None` (and a
    /// warning, once) when there are none or they make no shape. A
    /// dynamic body's `mesh` is made `convex`: there are no contacts
    /// between two triangle meshes, so it would fall through a mesh floor.
    fn mesh_shape(
        &mut self,
        world: &FlintWorld,
        entity_id: EntityId,
        col: &ComponentView,
        kind: &str,
        scale: [f32; 3],
        body_type: &str,
    ) -> Option<SharedShape> {
        let Some(mesh) = self.meshes.get(&entity_id).cloned() else {
            if self.mesh_coming.contains(&entity_id)
                || waits_for_runtime_mesh(world, entity_id, col)
            {
                // Its triangles come when the game uploads the mesh or the
                // procgen queue makes it, and the collider is made again
                // then (#1222): a box of `size` until then, said quietly
                tracing::debug!(
                    "physics: {}'s `{kind}` collider waits for its triangles",
                    world.get_name(entity_id).unwrap_or("?")
                );
                return None;
            }
            col.report("shape", || {
                Diagnostic::warning(
                    codes::NEEDS_COMPONENT,
                    format!("a `{kind}` collider has no triangles, so it is a box of `size`"),
                )
                .hint(
                    "it takes them from `collider.model`, else the entity's `model.asset`: \
                     name a model whose file is found or a procgen spec makes",
                )
            });
            return None;
        };
        let convex = kind == "convex" || body_type == "dynamic";
        if kind == "mesh" && convex {
            col.report("shape", || {
                Diagnostic::warning(
                    codes::NEEDS_COMPONENT,
                    "a dynamic body's `mesh` collider is made `convex`",
                )
                .hint(
                    "two triangle meshes never touch, so a dynamic mesh would fall \
                     through a mesh floor; say `convex`, or build it from boxes",
                )
            });
        }
        let offset = col.vec3("offset", [0.0; 3]);
        let rotation = col.vec3("rotation", [0.0; 3]);
        let mut bits = [0u32; 9];
        for (i, v) in scale.iter().chain(&offset).chain(&rotation).enumerate() {
            bits[i] = v.to_bits();
        }
        let double_sided = !convex && col.bool("double_sided", false);
        let key = (Arc::as_ptr(&mesh) as usize, convex, double_sided, bits);
        if let Some((_, shape)) = self.mesh_shapes.get(&key) {
            return shape.clone();
        }

        let q = euler_deg_to_quat(rotation[0], rotation[1], rotation[2]);
        let points: Vec<Point<f32>> = mesh
            .positions
            .iter()
            .map(|p| {
                let r = quat_rotate_vec3(&q, *p);
                point![
                    (r[0] + offset[0]) * scale[0],
                    (r[1] + offset[1]) * scale[1],
                    (r[2] + offset[2]) * scale[2]
                ]
            })
            .collect();
        let shape = if convex {
            if points.len() < 4 {
                None
            } else {
                SharedShape::convex_hull(&points)
            }
        } else {
            surface_shape(&points, &mesh.triangles, double_sided)
        };
        if shape.is_none() {
            col.report("shape", || {
                Diagnostic::warning(
                    codes::NEEDS_COMPONENT,
                    format!(
                        "the model's {} points and {} triangles make no `{}` shape, so it is a box of `size`",
                        mesh.positions.len(),
                        mesh.triangles.len(),
                        if convex { "convex" } else { "mesh" }
                    ),
                )
                .hint("a hull needs four points that are not on one plane")
            });
        }
        self.mesh_shapes.insert(key, (mesh, shape.clone()));
        shape
    }

    /// Entities whose `mesh` or `convex` collider wants triangles, and the
    /// model each names: `collider.model`, else `model.asset`. A host
    /// reads these before its models load (a model of several nodes gives
    /// its `model` to the children it is expanded into), then hands the
    /// triangles over with [`set_mesh`](Self::set_mesh).
    pub fn mesh_requests(world: &FlintWorld) -> Vec<(EntityId, String)> {
        let mut wanted = Vec::new();
        for &entity_id in world.entities_with_component(components::COLLIDER) {
            let col = world.view(entity_id, components::COLLIDER);
            if !matches!(col.opt_str("shape"), Some("mesh" | "convex")) {
                continue;
            }
            // A hull of its own points wants no model's triangles (#1988)
            if col.opt_str("shape") == Some("convex") && inline_points(&col).is_some() {
                continue;
            }
            let asset = col.opt_str("model").or_else(|| {
                let model = world.view(entity_id, comp::MODEL);
                (!model.bool("runtime", false))
                    .then(|| model.opt_str("asset"))
                    .flatten()
            });
            if let Some(asset) = asset.filter(|a| !a.is_empty()) {
                wanted.push((entity_id, asset.to_string()));
            }
        }
        wanted
    }

    /// Hand over the triangles of an entity's `mesh` or `convex` collider,
    /// in the entity's own space (as its model is drawn). Before its body
    /// is made, the body takes them; after, its collider is made again
    /// from them at the next sync (#1222). The same triangles again change
    /// nothing.
    pub fn set_mesh(&mut self, entity_id: EntityId, mesh: Arc<ColliderMesh>) {
        self.mesh_coming.remove(&entity_id);
        if let Some(old) = self.meshes.insert(entity_id, mesh.clone()) {
            if Arc::ptr_eq(&old, &mesh) {
                return;
            }
            // Drop the shapes no entity's triangles make any more
            drop(old);
            self.mesh_shapes
                .retain(|_, (made_from, _)| Arc::strong_count(made_from) > 1);
        }
        if self.body_map.contains_key(&entity_id) && !self.reshape_pending.contains(&entity_id) {
            self.reshape_pending.push(entity_id);
        }
    }

    /// An entity's triangles are coming (see
    /// [`PhysicsSystem::expect_collider_mesh`](crate::PhysicsSystem::expect_collider_mesh)).
    pub fn expect_mesh(&mut self, entity_id: EntityId) {
        if !self.meshes.contains_key(&entity_id) {
            self.mesh_coming.insert(entity_id);
        }
    }

    /// How many mesh shapes are kept.
    #[cfg(test)]
    pub(crate) fn mesh_shapes_len(&self) -> usize {
        self.mesh_shapes.len()
    }

    /// The triangles handed over for an entity, if any.
    pub fn mesh_of(&self, entity_id: EntityId) -> Option<&Arc<ColliderMesh>> {
        self.meshes.get(&entity_id)
    }

    /// A `collider` is only ever given to physics as part of its entity's
    /// `rigidbody` (the loop above), so one without a rigidbody collides
    /// with nothing. Say so, once per entity, the second pass it is seen
    /// that way. Terrain and spline meshes register their own trimesh and
    /// are in `synced_entities`, so they are not this.
    ///
    /// `fresh` is what `sync_to_physics` read from the world's log: with
    /// it, only those entities and the ones seen alone last pass are
    /// looked at (#1839).
    fn report_lone_colliders(&mut self, world: &FlintWorld, fresh: Option<&[EntityId]>) {
        let with_collider = world.entities_with_component(components::COLLIDER);
        // Seen alone on an earlier pass: one still alone now is reported
        let waiting = std::mem::take(&mut self.lone_colliders);
        let candidates: Vec<EntityId> = match fresh {
            Some(ids) => {
                let mut ids: Vec<EntityId> = ids
                    .iter()
                    .chain(&waiting)
                    .copied()
                    .filter(|id| with_collider.contains(id))
                    .collect();
                ids.sort_unstable();
                ids.dedup();
                ids
            }
            None => with_collider.iter().copied().collect(),
        };
        for entity_id in candidates {
            if self.synced_entities.contains(&entity_id) || self.lone_reported.contains(&entity_id)
            {
                continue;
            }
            if !waiting.contains(&entity_id) {
                self.lone_colliders.insert(entity_id);
                continue;
            }
            self.lone_reported.insert(entity_id);
            world.view(entity_id, components::COLLIDER).report("", || {
                Diagnostic::warning(
                    codes::NEEDS_COMPONENT,
                    "a collider with no rigidbody collides with nothing",
                )
                .hint(
                    "add a `rigidbody` to the entity, `body_type = \"static\"` for scenery, \
                     or remove the collider",
                )
            });
        }
    }

    /// Rigid world pose of an entity as physics sees it: the world matrix's
    /// translation and rotation, plus the sprite anchor lift and the 2D z clamp.
    fn body_world_pose(
        &mut self,
        world: &FlintWorld,
        entity_id: EntityId,
        mode_2d: bool,
    ) -> Isometry<f32> {
        let mat = world
            .get_world_matrix(entity_id)
            .unwrap_or_else(|| flint_core::Transform::IDENTITY.to_matrix());
        let (pos, quat) = mat4_to_rigid(&mat);

        // Scale is the collider's (`collider_shape`). A shear (#625, or a
        // non-uniform scale above a rotation) has no rigid body: the
        // collider is placed by the matrix's rotation alone and keeps its
        // square shape.
        let skew = flint_core::mat4_skew(&mat);
        if skew > 1e-3 && self.warned.insert(entity_id) {
            tracing::warn!(
                "physics: entity {:?} is sheared (basis {:.1} degrees off square); bodies and colliders ignore shear",
                world.get_name(entity_id).unwrap_or("?"),
                90.0 - skew.clamp(0.0, 1.0).acos().to_degrees()
            );
        }

        let z = if mode_2d { 0.0 } else { pos.z };
        let translation =
            na::Vector3::new(pos.x, pos.y + sprite_anchor_offset_y(world, entity_id), z);
        Isometry::from_parts(translation.into(), quat_to_na(quat))
    }

    /// World matrix of `parent` for writing a child body back as a local pose.
    /// The chain is composed from the nearest ancestor that has a body,
    /// using that body's simulated pose rather than its ECS transform: a
    /// kinematic ancestor trails its scripted pose by the accumulator
    /// remainder (see `update_kinematic_bodies`), and the child's simulated
    /// pose is relative to where the body is, not where the script put it.
    /// Falls back to the ECS world matrix when no ancestor has a body.
    fn parent_world_matrix(
        &self,
        world: &FlintWorld,
        physics: &PhysicsWorld,
        parent: EntityId,
    ) -> Option<[[f32; 4]; 4]> {
        let mut locals: Vec<[[f32; 4]; 4]> = Vec::new();
        let mut cur = parent;
        loop {
            if let Some(body) = self
                .body_map
                .get(&cur)
                .and_then(|h| physics.get_rigid_body(*h))
            {
                let lift = sprite_anchor_offset_y(world, cur);
                let mut iso = *body.position();
                iso.translation.vector.y -= lift;
                // The body is rigid; the entity's own scale goes back on,
                // so its children's local poses are in its scaled frame
                let mut mat = iso_to_mat4(&iso);
                let [kx, ky, kz] = world_scale(world, cur);
                for (col, k) in mat.iter_mut().take(3).zip([kx, ky, kz]) {
                    for c in col.iter_mut().take(3) {
                        *c *= k;
                    }
                }
                for local in locals.iter().rev() {
                    mat = flint_core::mat4_mul(&mat, local);
                }
                return Some(mat);
            }
            // A bare ancestor (no transform) is a grouping node: identity.
            locals.push(
                world
                    .get_transform(cur)
                    .unwrap_or(Transform::IDENTITY)
                    .to_matrix(),
            );
            match world.get_parent(cur) {
                Some(p) => cur = p,
                None => return Some(world.get_frame_matrix(parent)),
            }
        }
    }

    /// Write simulated poses back to entity transforms (dynamic bodies only).
    /// A parented body is written as a local pose against the parent's world matrix.
    pub fn sync_from_physics(&mut self, world: &mut FlintWorld, physics: &PhysicsWorld) {
        // Read everything from the immutable world first, then write.
        let mut writes: Vec<(EntityId, u64, Written, Vec3, [f32; 4])> = Vec::new();

        // The dynamic bodies only: a static one is never written back
        for entity_id in &self.dynamic_bodies {
            let Some(body_handle) = self.body_map.get(entity_id) else {
                continue;
            };
            let body = match physics.get_rigid_body(*body_handle) {
                Some(b) => b,
                None => continue,
            };

            // Only sync dynamic bodies back (static/kinematic are controlled by game logic)
            if !body.is_dynamic() {
                continue;
            }

            let Some(stamp) = world.write_stamp(*entity_id) else {
                continue;
            };

            // At rest where it was last written, and nothing of its entity
            // written since: the world has it already, and a write would
            // have everything that keeps what it read look again. (Under a
            // parent, what moves that moves its local pose.)
            let iso = body.position();
            let parent = world.get_parent(*entity_id);
            let last = self
                .bodies_seen
                .get(entity_id)
                .and_then(|seen| seen.written)
                .filter(|last| last.stamp == stamp);
            if parent.is_none() && last.is_some_and(|last| last.at == *iso) {
                continue;
            }
            let (lift, flat) = match last {
                Some(last) => (last.lift, last.flat),
                None => (
                    sprite_anchor_offset_y(world, *entity_id),
                    world
                        .view(*entity_id, components::RIGIDBODY)
                        .bool("mode_2d", false),
                ),
            };
            let t = iso.translation.vector;
            // Reverse the sprite anchor lift applied when the body was placed
            let world_pos = Vec3::new(t.x, t.y - lift, t.z);
            let world_quat = na_to_quat(&iso.rotation);

            let (mut local_pos, local_quat) =
                match parent.and_then(|p| self.parent_world_matrix(world, physics, p)) {
                    Some(parent_world) => {
                        // Rigid inverse, then out of the parent's scale: a
                        // child of a parent scaled 2 sits at half the distance
                        let (p, q) = rigid_inverse_apply(&parent_world, world_pos, world_quat);
                        // (unit scale divides by nothing, so it writes what it did)
                        let [kx, ky, kz] = unit_snapped(mat4_scale(&parent_world));
                        let unscale = |v: f32, k: f32| if k > 1e-10 { v / k } else { v };
                        (
                            Vec3::new(unscale(p.x, kx), unscale(p.y, ky), unscale(p.z, kz)),
                            q,
                        )
                    }
                    None => (world_pos, world_quat),
                };

            if flat {
                local_pos.z = 0.0;
            }

            let write = Written {
                stamp,
                at: *iso,
                lift,
                flat,
            };
            writes.push((*entity_id, stamp, write, local_pos, local_quat));
        }

        // When nothing was written since the passes before the step looked,
        // what is written here is all there is for them to look at, and a
        // pose is nothing to them but to a collider under the body
        let quiet = self.marks.all().map(|m| {
            world
                .written_since(*m)
                .is_some_and(|mut ids| ids.next().is_none())
        });

        for (entity_id, before, mut write, pos, quat) in writes {
            let Some(mut components) = world.get_components_mut(entity_id) else {
                continue;
            };
            components.set_numbers(
                comp::TRANSFORM,
                &[
                    ("position", &[pos.x, pos.y, pos.z]),
                    ("rotation_quat", &quat),
                ],
            );
            write.stamp = components.stamp();
            if !world.children(entity_id).is_empty() {
                self.posed.push(entity_id);
            }
            // A pose is no layer, mask or scale: when the collider's last
            // look was at the stamp just before this write, it stays seen
            // (#1221), so a falling body is not looked at every step
            if let Some(seen) = self.seen.get_mut(&entity_id) {
                if seen.stamp == Some(before) {
                    seen.stamp = Some(write.stamp);
                }
            }
            // Nor is it a `rigidbody` field (#1773), and it is the pose a
            // script's write is told from (#1650): the same numbers read
            // back as `pose_of` reads them, an f32 through an f64
            if let Some(seen) = self.bodies_seen.get_mut(&entity_id) {
                if seen.stamp == Some(before) {
                    seen.stamp = Some(write.stamp);
                }
                seen.pose = Some(([pos.x, pos.y, pos.z], quat_normalize(&quat)));
                seen.written = Some(write);
            }
        }
        let now = world.write_mark();
        for (mark, quiet) in self.marks.all().into_iter().zip(quiet) {
            if quiet {
                *mark = now;
            }
        }
    }

    /// Bring made bodies up to their `rigidbody` tables each step (#1773):
    /// `body_type`, `mode_2d`, `mass`, the two dampings, `gravity_scale`,
    /// `ccd` and `soft_ccd`, set on the same body,
    /// which is woken. A body whose entity wasn't written since the last
    /// look is skipped unread, and only a field whose value as written
    /// moved is set, so a package that sets a body's damping or mass
    /// itself keeps it until the field is written. Runs before the
    /// kinematic poses, so a body made kinematic this step is posed this
    /// step and one let go is not.
    ///
    /// A dynamic body whose transform was written since the last look
    /// (not by `sync_from_physics`: a script's `set_position`,
    /// `set_rotation`, a tween) is moved there, keeping its velocity
    /// (#1650); before, the step's write-back put it straight back. Its
    /// fields are set first, so a body made dynamic and placed in one
    /// frame starts where it was put.
    pub fn update_bodies(&mut self, world: &FlintWorld, physics: &mut PhysicsWorld) {
        let mut changed: Vec<(EntityId, RigidBodyHandle, [bool; BODY_FIELDS.len()], bool)> =
            Vec::new();
        let mut placed: Vec<(EntityId, RigidBodyHandle)> = Vec::new();
        // Only a body whose entity was written can have moved a field
        // (#1839); every one when the world's log doesn't say
        let ids: Vec<EntityId> = match written_since(world, &mut self.marks.bodies) {
            Some(ids) => ids
                .into_iter()
                .filter(|id| self.bodies_seen.contains_key(id))
                .collect(),
            None => self.bodies_seen.keys().copied().collect(),
        };
        for entity_id in ids {
            let Some(seen) = self.bodies_seen.get_mut(&entity_id) else {
                continue;
            };
            let stamp = world.write_stamp(entity_id);
            if stamp.is_some() && stamp == seen.stamp {
                continue;
            }
            seen.stamp = stamp;
            let pose = pose_of(world, entity_id);
            if pose != seen.pose {
                seen.pose = pose;
                // A body its package draws itself: the write is where the
                // package draws it, not a move (`draw_itself`)
                if !self.draw_themselves.contains(&entity_id) {
                    placed.push((entity_id, seen.handle));
                }
            }
            let rb = world.view(entity_id, components::RIGIDBODY);
            if !rb.exists() {
                continue;
            }
            let now = raw_fields(&rb, &BODY_FIELDS);
            if now == seen.fields {
                continue;
            }
            let moved: [bool; BODY_FIELDS.len()] =
                std::array::from_fn(|i| now[i] != seen.fields[i]);
            // Whether rotations were held to the z axis, from the fields as
            // they were: only then (or when they will be) are they set
            let was_2d = seen.fields[MODE_2D].as_ref().and_then(|v| v.as_bool()) == Some(true);
            seen.fields = now;
            changed.push((entity_id, seen.handle, moved, was_2d));
        }

        for (entity_id, handle, moved, was_2d) in changed {
            self.rereads.bodies += 1;
            self.change_body(world, physics, entity_id, handle, moved, was_2d);
        }

        for (entity_id, handle) in placed {
            self.place_body(world, physics, entity_id, handle);
        }
    }

    /// Whether the entity's transform was moved since physics last wrote or
    /// read its pose (#1650): its body goes there at the next step's
    /// sync-in, and until then it stands somewhere no step left it.
    pub(crate) fn moved_by_hand(&self, world: &FlintWorld, entity_id: EntityId) -> bool {
        self.bodies_seen.get(&entity_id).is_some_and(|seen| {
            let stamp = world.write_stamp(entity_id);
            (stamp.is_none() || stamp != seen.stamp) && pose_of(world, entity_id) != seen.pose
        })
    }

    /// Move a dynamic body to where its transform now says (#1650): the
    /// world pose a body is made at (parents, sprite lift, 2D clamp),
    /// woken, its velocity kept. A kinematic body is posed by
    /// `update_kinematic_bodies` and a fixed one stays where it was made.
    fn place_body(
        &mut self,
        world: &FlintWorld,
        physics: &mut PhysicsWorld,
        entity_id: EntityId,
        handle: RigidBodyHandle,
    ) {
        if !physics
            .rigid_body_set
            .get(handle)
            .is_some_and(|b| b.is_dynamic())
        {
            return;
        }
        let mode_2d = world
            .view(entity_id, components::RIGIDBODY)
            .bool("mode_2d", false);
        let iso = self.body_world_pose(world, entity_id, mode_2d);
        if let Some(body) = physics.rigid_body_set.get_mut(handle) {
            body.set_position(iso, true);
            self.rereads.placed += 1;
        }
    }

    /// Set the `rigidbody` fields marked in `moved` on an entity's body.
    fn change_body(
        &mut self,
        world: &FlintWorld,
        physics: &mut PhysicsWorld,
        entity_id: EntityId,
        handle: RigidBodyHandle,
        moved: [bool; BODY_FIELDS.len()],
        was_2d: bool,
    ) {
        let rb = world.view(entity_id, components::RIGIDBODY);
        let body_type = rb.choice("body_type", BODY_TYPES, "static");
        let mode_2d = rb.bool("mode_2d", false);
        let Some(body) = physics.rigid_body_set.get_mut(handle) else {
            return;
        };
        let was_fixed = body.is_fixed();
        let was_dynamic = body.is_dynamic();

        if moved[BODY_TYPE] {
            body.set_body_type(body_type_of(body_type), true);
            // A body made kinematic mid-frame is posed from where it is
            self.kin_frame_start.remove(&handle);
            self.file_body(entity_id, body.body_type());
        }
        if moved[BODY_TYPE] || moved[MODE_2D] {
            // A 2D body turns about z only while dynamic, as when made
            if mode_2d || was_2d {
                let free = !(mode_2d && body.is_dynamic());
                body.set_enabled_rotations(free, free, true, true);
            }
        }
        if moved[LINEAR_DAMPING] {
            body.set_linear_damping(rb.f32("linear_damping", 0.0));
        }
        if moved[ANGULAR_DAMPING] {
            body.set_angular_damping(rb.f32("angular_damping", 0.0));
        }
        if moved[GRAVITY_SCALE] {
            body.set_gravity_scale(rb.f32("gravity_scale", 1.0), true);
        }
        if moved[CCD] {
            body.enable_ccd(rb.bool("ccd", false));
        }
        if moved[SOFT_CCD] {
            body.set_soft_ccd_prediction(rb.f32("soft_ccd", 0.0).max(0.0));
        }
        let is_fixed = body.is_fixed();
        let is_dynamic = body.is_dynamic();
        if !is_fixed {
            body.wake_up();
        }

        if moved[MASS] {
            let mass = body_mass(world, entity_id, &rb);
            match self.collider_map.get(&entity_id).copied() {
                Some(col) => self.carry_mass(physics, entity_id, handle, col, mass),
                None => {
                    if let Some(body) = physics.rigid_body_set.get_mut(handle) {
                        body.set_additional_mass_properties(
                            sphere_mass(Vector::zeros(), mass),
                            true,
                        );
                        body.recompute_mass_properties_from_colliders(&physics.collider_set);
                    }
                }
            }
        }

        // The fixed colliders changed (a nav grid looks again), where the
        // body's colliders are: each joined or left the fixed set
        if was_fixed != is_fixed {
            let region = physics.rigid_body_set.get(handle).and_then(|body| {
                body.colliders()
                    .iter()
                    .filter_map(|c| physics.collider_set.get(*c))
                    .map(|c| c.compute_aabb())
                    .reduce(|a, b| a.merged(&b))
            });
            if let Some(region) = region {
                physics.touch_static(region);
            }
        }
        // A dynamic body's `mesh` is a hull, and a 2D box is thin: the
        // collider again, for what the body now is
        let col = world.view(entity_id, components::COLLIDER);
        let shape = col.choice("shape", COLLIDER_SHAPES, "box");
        if col.exists() && (moved[MODE_2D] || (shape == "mesh" && was_dynamic != is_dynamic)) {
            self.reshape(world, physics, entity_id);
        }
    }

    /// Update kinematic bodies from ECS transforms each fixed step.
    /// This lets animated or scripted entities (doors, a vehicle root) move
    /// their colliders and drag any jointed dynamic children along.
    ///
    /// Scripts pose kinematic bodies once per frame, but physics runs on a
    /// fixed accumulator: a frame may run zero, one or several steps. Handing
    /// the whole frame's motion to whichever step comes next makes the body's
    /// step velocity swing between double and zero, and the joint solver
    /// passes that swing straight into jointed children (a prismatic wheel
    /// rings along its free axis in proportion to speed). This is step
    /// `step_idx` within a frame spanning `frame_span` steps: the target is interpolated
    /// from the pose at the frame's first step so every step carries an even
    /// share of the motion. `(0, 1)` is a lone step and reaches the target.
    pub fn update_kinematic_bodies(
        &mut self,
        world: &FlintWorld,
        physics: &mut PhysicsWorld,
        step_idx: usize,
        frame_span: f32,
    ) {
        // `frame_span` is the wall time since the last step in steps: the
        // frame's step count plus the accumulator remainder. Step `i` moves
        // the body to `(i + 1) / span` of the way from its frame-start pose to
        // the scripted pose, so every step covers the same share of the
        // scripted motion; the remainder (under one step) is left for the
        // next frame, where it is part of that frame's span.
        let span = if frame_span.is_finite() {
            frame_span.max(1.0)
        } else {
            1.0
        };
        let first_step = step_idx == 0;
        let frac = ((step_idx + 1) as f32 / span).min(1.0);
        // The kinematic bodies only (#1839)
        let handles: Vec<(EntityId, RigidBodyHandle)> = self
            .kinematic_bodies
            .iter()
            .filter_map(|e| self.body_map.get(e).map(|h| (*e, *h)))
            .collect();
        if first_step {
            self.kin_frame_start.clear();
        }

        for (entity_id, body_handle) in handles {
            let body = match physics.get_rigid_body(body_handle) {
                Some(b) => b,
                None => continue,
            };

            // Only update kinematic bodies (not static or dynamic)
            if !body.is_kinematic() {
                continue;
            }

            if world.get_components(entity_id).is_none() {
                continue;
            }

            // Skip a body its controller moves itself (`drive`: the
            // first-person package's player, #1618)
            if self.driven.contains(&entity_id) {
                continue;
            }

            let mode_2d = world
                .view(entity_id, components::RIGIDBODY)
                .bool("mode_2d", false);
            let iso = self.body_world_pose(world, entity_id, mode_2d);

            if let Some(body_mut) = physics.rigid_body_set.get_mut(body_handle) {
                let cur = *body_mut.position();
                let start = *self.kin_frame_start.entry(body_handle).or_insert(cur);
                let next = if frac >= 1.0 {
                    iso
                } else {
                    start.lerp_slerp(&iso, frac)
                };
                body_mut.set_next_kinematic_position(next);
            }
        }
    }

    /// Bring already-made colliders up to the ECS each step: `is_sensor`
    /// (scripts make dead enemies non-solid), and since #1221 `layer`,
    /// `mask` and the entity's world scale. A step where nothing changed
    /// compares raw values only (see [`ColliderSeen`]): the groups are
    /// resolved again only when `layer` or `mask` was written, and the
    /// shape is remade only when the scale moved.
    pub fn update_colliders(&mut self, world: &FlintWorld, physics: &mut PhysicsWorld) {
        let mut moved: Vec<(EntityId, ColliderHandle, [f32; 3])> = Vec::new();
        // Only a collider whose entity, or an ancestor, was written can
        // need a look (#1839): those entities and everything under them,
        // or every collider when the world's log doesn't say
        let ids: Vec<EntityId> = match written_since(world, &mut self.marks.colliders) {
            Some(mut written) => {
                written.append(&mut self.posed);
                let mut ids = Vec::new();
                let mut under = Vec::new();
                for id in written {
                    under.push(id);
                    while let Some(e) = under.pop() {
                        if self.seen.contains_key(&e) {
                            ids.push(e);
                        }
                        under.extend_from_slice(world.children(e));
                    }
                }
                ids.sort_unstable();
                ids.dedup();
                ids
            }
            None => {
                self.posed.clear();
                self.seen.keys().copied().collect()
            }
        };
        let layers = &self.layers;
        let rereads = &mut self.rereads;
        let seen_of = &mut self.seen;
        for entity_id in ids {
            let Some(seen) = seen_of.get_mut(&entity_id) else {
                continue;
            };
            // Nothing of the entity, nor of an ancestor, written since the
            // last look: nothing to read (a parent link that changed moved
            // the child's stamp, so the ancestors are still these)
            let stamp = world.write_stamp(entity_id);
            if stamp.is_some()
                && stamp == seen.stamp
                && seen.scale.as_ref().is_none_or(|s| {
                    s.chain[1..]
                        .iter()
                        .all(|link| world.write_stamp(link.id) == Some(link.stamp))
                })
            {
                continue;
            }
            seen.stamp = stamp;
            rereads.looks += 1;

            let col_handle = seen.handle;
            let col = world.view(entity_id, components::COLLIDER);
            if !col.exists() {
                continue;
            }
            let wants_sensor = col.bool("is_sensor", false);
            let fixed = physics.is_fixed_collider(col_handle);
            if let Some(collider) = physics.collider_set.get_mut(col_handle) {
                if collider.is_sensor() != wants_sensor {
                    collider.set_sensor(wants_sensor);
                    if fixed {
                        let region = collider.compute_aabb();
                        physics.touch_static(region);
                    }
                }
            }

            // Layer and mask, compared as written
            let layer = col.raw("layer");
            let mask = col.raw("mask");
            if layer != seen.layer.as_ref() || mask != seen.mask.as_ref() {
                rereads.groups += 1;
                seen.layer = layer.cloned();
                seen.mask = mask.cloned();
                let groups = groups_in(layers, &col);
                if let Some(collider) = physics.collider_set.get_mut(col_handle) {
                    if collider.collision_groups() != groups {
                        collider.set_collision_groups(groups);
                        // A body at rest would not notice what it now
                        // meets, or no longer meets, until nudged
                        if let Some(b) = collider
                            .parent()
                            .and_then(|h| physics.rigid_body_set.get_mut(h))
                        {
                            b.wake_up();
                        }
                    }
                }
            }

            // Friction, restitution and their combine rules (#1773),
            // compared as written; a host's trimesh keeps the host's
            if let Some(surface) = &mut seen.surface {
                let now = raw_fields(&col, &SURFACE_FIELDS);
                if now != *surface {
                    rereads.surfaces += 1;
                    *surface = now;
                    if let Some(collider) = physics.collider_set.get_mut(col_handle) {
                        collider.set_friction(col.f32("friction", 0.5));
                        collider.set_restitution(col.f32("restitution", 0.0));
                        collider.set_friction_combine_rule(combine_rule(col.choice(
                            "friction_combine",
                            COMBINE_RULES,
                            "average",
                        )));
                        collider.set_restitution_combine_rule(combine_rule(col.choice(
                            "restitution_combine",
                            COMBINE_RULES,
                            "average",
                        )));
                        // A body at rest on a slope it can now slide down
                        if let Some(b) = collider
                            .parent()
                            .and_then(|h| physics.rigid_body_set.get_mut(h))
                        {
                            b.wake_up();
                        }
                    }
                }
            }

            // Scale: the world scale is asked for only when a
            // `transform.scale` up the chain (or the chain) changed
            if let Some(scale) = &mut seen.scale {
                if !refresh_chain(world, entity_id, &mut scale.chain) {
                    rereads.scales += 1;
                    let now = world_scale(world, entity_id);
                    if !(0..3).all(|i| close(now[i], scale.built[i])) {
                        scale.built = now;
                        moved.push((entity_id, col_handle, now));
                    }
                }
            }
        }

        // Shapes are remade after the loop, which borrows the records the
        // shape builder's caches sit beside
        for (entity_id, col_handle, scale) in moved {
            self.rescale_collider(world, physics, entity_id, col_handle, scale);
        }
    }

    /// Remake one collider's shape and its pose on the body at `scale`,
    /// as `sync_to_physics` made them, through `collider_shape` (and so the
    /// mesh-shape cache). The body is woken: it may now overlap what it
    /// rests on, or have room to fall.
    fn rescale_collider(
        &mut self,
        world: &FlintWorld,
        physics: &mut PhysicsWorld,
        entity_id: EntityId,
        col_handle: ColliderHandle,
        scale: [f32; 3],
    ) {
        self.rereads.shapes += 1;
        let col = world.view(entity_id, components::COLLIDER);
        let rb = world.view(entity_id, components::RIGIDBODY);
        // An unknown `body_type` was reported when the body was made, and
        // a field is reported once
        let body_type = rb.choice("body_type", BODY_TYPES, "static");
        let mode_2d = rb.bool("mode_2d", false);
        let (shape, local) = self.collider_shape(world, entity_id, &col, scale, mode_2d, body_type);
        let fixed = physics.is_fixed_collider(col_handle);
        let Some(collider) = physics.collider_set.get_mut(col_handle) else {
            return;
        };
        let local = local.unwrap_or_else(Isometry::identity);
        // Where the old shape was, and where the new one will be: the
        // collider's own pose follows its new place on the body only at
        // the next step
        let was = collider.compute_aabb();
        let now = collider
            .parent()
            .and_then(|b| physics.rigid_body_set.get(b))
            .map(|b| shape.compute_aabb(&(b.position() * local)));
        collider.set_shape(shape);
        collider.set_position_wrt_parent(local);
        if let Some(body_handle) = collider.parent() {
            self.recarry_mass(physics, entity_id, body_handle, col_handle);
            if let Some(b) = physics.rigid_body_set.get_mut(body_handle) {
                b.wake_up();
            }
        }
        if fixed {
            physics.touch_static(now.map_or(was, |now| was.merged(&now)));
        }
    }

    // ------------------------------------------------------------------
    // Joints (ADR 0069)
    // ------------------------------------------------------------------

    /// Create joints for entities carrying a `joint` component.
    ///
    /// The jointed entity is `body2`; `joint.parent` (an entity name) or, when
    /// empty, the transform parent is `body1`. Both must already have bodies;
    /// an entity whose bodies are not ready yet is retried on the next step.
    /// Anchors and axes are authored in the child's local frame and converted
    /// into each body's frame from the current world matrices.
    pub fn sync_joints(&mut self, world: &FlintWorld, physics: &mut PhysicsWorld) {
        for &entity_id in world.entities_with_component(components::JOINT) {
            if self.joint_map.contains_key(&entity_id) {
                continue;
            }
            let jd = world.view(entity_id, components::JOINT);
            if !jd.exists() {
                continue;
            }

            let kind = joint_kind(&jd);

            let parent_name = jd.str("parent", "");
            let parent_id = if parent_name.is_empty() {
                world.get_parent(entity_id)
            } else {
                world.get_id(parent_name)
            };
            let Some(parent_id) = parent_id else {
                if self.warned.insert(entity_id) {
                    tracing::warn!(
                        "physics: joint on {:?} has no parent (set joint.parent or a transform parent)",
                        world.get_name(entity_id).unwrap_or("?")
                    );
                }
                continue;
            };

            let (Some(&parent_handle), Some(&child_handle)) =
                (self.body_map.get(&parent_id), self.body_map.get(&entity_id))
            else {
                // Bodies not created yet (e.g. a rigidbody added later); retry next step.
                continue;
            };

            let child_world = world
                .get_world_matrix(entity_id)
                .unwrap_or_else(|| flint_core::Transform::IDENTITY.to_matrix());
            let parent_world = world
                .get_world_matrix(parent_id)
                .unwrap_or_else(|| flint_core::Transform::IDENTITY.to_matrix());
            let (child_pos, child_quat) = mat4_to_rigid(&child_world);

            // The anchor is metres along the child's axes, its scale not
            // applied: scenes are written that way (a bob drawn at 0.56
            // names its pivot 1.6 m off), so a scaled jointed body is told
            // once rather than having its pivot moved (#729)
            let anchor = jd.vec3("anchor", [0.0; 3]);
            let axis = jd.vec3("axis", [1.0, 0.0, 0.0]);
            let scale = unit_snapped(mat4_scale(&child_world));
            if scale != [1.0; 3] && self.joint_scale_warned.insert(entity_id) {
                tracing::warn!(
                    "physics: jointed entity {:?} has world scale [{:.3}, {:.3}, {:.3}]; its collider takes the scale, but `joint.anchor` is metres along its axes, unscaled",
                    world.get_name(entity_id).unwrap_or("?"),
                    scale[0],
                    scale[1],
                    scale[2]
                );
            }

            // Parent anchor/axis come from the world-space anchor expressed
            // in the parent's frame.
            let a_world = quat_rotate_vec3(&child_quat, anchor);
            let anchor_world = Vec3::new(
                child_pos.x + a_world[0],
                child_pos.y + a_world[1],
                child_pos.z + a_world[2],
            );
            let (anchor_parent, rel_quat) =
                rigid_inverse_apply(&parent_world, anchor_world, child_quat);
            let axis_child = normalize_or_x(axis);
            let axis_parent = normalize_or_x(quat_rotate_vec3(&rel_quat, axis_child));

            let a_c = point![anchor[0], anchor[1], anchor[2]];
            let a_p = point![anchor_parent.x, anchor_parent.y, anchor_parent.z];
            let ax_c = na::UnitVector3::new_normalize(na::Vector3::from(axis_child));
            let ax_p = na::UnitVector3::new_normalize(na::Vector3::from(axis_parent));

            let (frame1, frame2) = match kind {
                // X of each body's frame along the joint's axis there
                JointKind::Hinge | JointKind::Prismatic => {
                    (joint::frame(a_p, ax_p), joint::frame(a_c, ax_c))
                }
                JointKind::Spherical => (
                    Isometry::from(Translation::from(a_p)),
                    Isometry::from(Translation::from(a_c)),
                ),
                JointKind::Fixed => (
                    Isometry::from_parts(a_p.coords.into(), quat_to_na(rel_quat)),
                    Isometry::from(Translation::from(a_c)),
                ),
            };
            let params = read_joint_params(&jd, kind);
            let mut joint = Joint::new(kind, frame1, frame2);
            joint.contacts_enabled = jd.bool("contacts_enabled", false);
            params.apply(&mut joint);

            let handle = physics.insert_joint(parent_handle, child_handle, joint);
            // (Hanging on a kinematic body that moves, it is kept awake by
            // the step)
            if let Some(body) = physics.get_rigid_body_mut(child_handle) {
                body.wake_up();
            }
            self.joint_map.insert(entity_id, handle);
            self.joint_cache.insert(entity_id, params);
        }
    }

    /// Push changed motor targets / gains / limits from the `joint` component
    /// into the live joint. Cheap: one component read per jointed entity, and
    /// the joint is only touched when something differs from the last push.
    pub fn update_joint_targets(&mut self, world: &FlintWorld, physics: &mut PhysicsWorld) {
        for (entity_id, handle) in &self.joint_map {
            let jd = world.view(*entity_id, components::JOINT);
            if !jd.exists() {
                continue;
            }
            let kind = joint_kind(&jd);
            if kind == JointKind::Fixed {
                continue;
            }
            let params = read_joint_params(&jd, kind);
            if self.joint_cache.get(entity_id) == Some(&params) {
                continue;
            }
            if let Some(joint) = physics.get_joint_mut(*handle) {
                params.apply(&mut joint.data);
            }
            if let Some(body) = self
                .body_map
                .get(entity_id)
                .and_then(|h| physics.get_rigid_body_mut(*h))
            {
                body.wake_up();
            }
            self.joint_cache.insert(*entity_id, params);
        }
    }

    /// Forget every joint attached to `body_handle` (the world drops them itself
    /// when the body is removed; this keeps the maps from dangling).
    pub(crate) fn forget_joints_of_body(
        &mut self,
        body_handle: RigidBodyHandle,
        physics: &PhysicsWorld,
    ) {
        let stale: Vec<EntityId> = self
            .joint_map
            .iter()
            .filter(|(_, h)| {
                physics
                    .joint_set
                    .get(**h)
                    .map(|j| j.body1 == body_handle || j.body2 == body_handle)
                    .unwrap_or(true)
            })
            .map(|(e, _)| *e)
            .collect();
        for e in stale {
            self.joint_map.remove(&e);
            self.joint_cache.remove(&e);
        }
    }

    /// Re-seat jointed dynamic bodies on their kinematic parents after a step.
    ///
    /// The solver is soft: a joint to a scripted parent that speeds up or
    /// turns under the child trails it by a little, and what trails shows as
    /// a slip between the two parts of one thing. After the
    /// step, rebuild the child's pose from the parent's joint frame: locked
    /// linear and angular axes are made exact, free axes keep the simulated
    /// coordinate (clamped to the joint's limits). Velocities are made to
    /// match: the parent's where the joint is, and the child's own along
    /// what is free, so springs still overshoot and settle, and a parent
    /// that stops dead doesn't leave its child shaking.
    ///
    /// Reaching a slide's limit also takes away the speed into it, so a stop
    /// is inelastic instead of trading impulses with the joint's own limit
    /// constraint step after step.
    pub fn project_kinematic_joints(&mut self, physics: &mut PhysicsWorld) {
        let mut updates: Vec<(RigidBodyHandle, Isometry<f32>, [Vector<f32>; 2])> = Vec::new();
        for &handle in self.joint_map.values() {
            let Some(joint) = physics.joint_set.get(handle) else {
                continue;
            };
            let (Some(b1), Some(b2)) = (
                physics.get_rigid_body(joint.body1),
                physics.get_rigid_body(joint.body2),
            ) else {
                continue;
            };
            if b1.is_dynamic() || !b2.is_dynamic() {
                continue;
            }
            let data = &joint.data;
            let f1 = b1.position() * data.frame1; // joint frame from the parent

            // A pose or a velocity that isn't a number would stay one for
            // good. Rebuild such a child from the parent frame at the motor's
            // target angle, at rest.
            let pose_finite = b2
                .position()
                .translation
                .vector
                .iter()
                .all(|c| c.is_finite())
                && b2.position().rotation.coords.iter().all(|c| c.is_finite());
            let vel_finite = b2.linvel().iter().all(|c| c.is_finite())
                && b2.angvel().iter().all(|c| c.is_finite());
            if !pose_finite || !vel_finite {
                let turns = matches!(data.kind, JointKind::Hinge | JointKind::Spherical);
                let rel = match data.motor.filter(|_| turns) {
                    Some(motor) => {
                        let mut v = na::Vector3::zeros();
                        v[data.axis] = 1.0;
                        na::UnitQuaternion::from_scaled_axis(v * motor.target)
                    }
                    None => na::UnitQuaternion::identity(),
                };
                let f2 = Isometry::from_parts(f1.translation, f1.rotation * rel);
                let pose = f2 * data.frame2.inverse();
                if self.nan_warned.insert(joint.body2) {
                    tracing::warn!(
                        "physics: jointed body {:?} went non-finite; re-seated on its parent at the motor target",
                        joint.body2
                    );
                }
                updates.push((joint.body2, pose, [Vector::zeros(); 2]));
                continue;
            }
            if b2.is_sleeping() {
                continue;
            }
            let f2 = b2.position() * data.frame2; // joint frame from the child
            let axis = f1.rotation * Vector::x(); // a hinge's, a slide's

            // Where the child is along its slide, held to the limits, and
            // how it is turned: a hinge keeps what of that is about its
            // axis, a ball joint all of it. What is locked is made exact.
            let mut slide = 0.0;
            let mut stopped = false;
            if data.kind == JointKind::Prismatic {
                let at = (f2.translation.vector - f1.translation.vector).dot(&axis);
                slide = data.limits.map_or(at, |[low, high]| at.clamp(low, high));
                stopped = slide != at;
            }
            let rel = f1.rotation.inverse() * f2.rotation;
            let rel = match data.kind {
                JointKind::Hinge => {
                    na::UnitQuaternion::from_scaled_axis(Vector::x() * joint::twist(&rel, 0))
                }
                JointKind::Spherical => rel,
                JointKind::Prismatic | JointKind::Fixed => na::UnitQuaternion::identity(),
            };
            let anchor = f1.translation.vector + axis * slide;
            let mut pose =
                Isometry::from_parts(anchor.into(), f1.rotation * rel) * data.frame2.inverse();
            // Products of f32 unit quaternions drift off unit norm
            pose.rotation = na::UnitQuaternion::new_normalize(pose.rotation.into_inner());

            // And the same of how it moves: as the parent does there, with
            // its own speed along the slide or about the axis
            let (w1, w2) = (b1.angvel(), b2.angvel());
            let angvel = match data.kind {
                JointKind::Hinge => w1 + axis * (w2 - w1).dot(&axis),
                JointKind::Spherical => *w2,
                JointKind::Prismatic | JointKind::Fixed => *w1,
            };
            let carried = b1.velocity_at_point(&anchor.into());
            let mut own = Vector::zeros();
            if data.kind == JointKind::Prismatic && !stopped {
                let there = b2.velocity_at_point(&f2.translation.vector.into());
                own = axis * (there - carried).dot(&axis);
            }
            let com = (pose * b2.mass_properties().local_com).coords;
            let linvel = carried + own + angvel.cross(&(com - anchor));

            let cur = b2.position();
            let moved = (pose.translation.vector - cur.translation.vector).norm_squared() > 1e-12
                || pose.rotation.angle_to(&cur.rotation) > 1e-5
                || (linvel - b2.linvel()).norm_squared() > 1e-8
                || (angvel - b2.angvel()).norm_squared() > 1e-8;
            if moved {
                updates.push((joint.body2, pose, [linvel, angvel]));
            }
        }
        for (handle, pose, [linvel, angvel]) in updates {
            if let Some(body) = physics.get_rigid_body_mut(handle) {
                body.set_position(pose, true);
                body.set_linvel(linvel, true);
                body.set_angvel(angvel, true);
            }
        }
    }

    /// Current joint coordinate of an entity's joint: hinge angle in degrees,
    /// prismatic displacement in metres, `None` for other kinds or no joint.
    pub fn joint_position(&self, entity_id: EntityId, physics: &PhysicsWorld) -> Option<f32> {
        let handle = *self.joint_map.get(&entity_id)?;
        let joint = physics.joint_set.get(handle)?;
        let b1 = physics.get_rigid_body(joint.body1)?;
        let b2 = physics.get_rigid_body(joint.body2)?;
        let at = joint.data.coordinate(b1.position(), b2.position())?;
        Some(match joint.data.kind {
            JointKind::Hinge => at.to_degrees(),
            _ => at,
        })
    }

    /// Get the rigid body handle for an entity
    pub fn get_body_handle(&self, entity_id: EntityId) -> Option<RigidBodyHandle> {
        self.body_map.get(&entity_id).copied()
    }

    /// Get the joint handle for a jointed entity
    #[cfg(test)]
    pub(crate) fn get_joint_handle(&self, entity_id: EntityId) -> Option<JointHandle> {
        self.joint_map.get(&entity_id).copied()
    }

    /// Check if an entity has been synced to physics
    pub fn is_synced(&self, entity_id: EntityId) -> bool {
        self.synced_entities.contains(&entity_id)
    }

    /// Register a trimesh collider from raw geometry and attach it to an existing rigid body.
    /// Used for procedural geometry like track surfaces that can't be approximated by primitives.
    pub fn register_trimesh(
        &mut self,
        entity_id: EntityId,
        physics: &mut PhysicsWorld,
        vertices: Vec<[f32; 3]>,
        indices: Vec<[u32; 3]>,
        body_handle: RigidBodyHandle,
        friction: f32,
        restitution: f32,
    ) {
        let points: Vec<Point<f32>> = vertices.into_iter().map(Point::from).collect();
        let Some(shape) = surface_shape(&points, &indices, true) else {
            return;
        };
        self.attach_trimesh(
            entity_id,
            physics,
            shape,
            body_handle,
            friction,
            restitution,
        );
    }

    /// A host's trimesh on its body.
    fn attach_trimesh(
        &mut self,
        entity_id: EntityId,
        physics: &mut PhysicsWorld,
        shape: SharedShape,
        body_handle: RigidBodyHandle,
        friction: f32,
        restitution: f32,
    ) {
        // On `default` until the next sync reads the entity's `collider`
        // layer, if it has one (`trimesh_pending`)
        let collider = ColliderBuilder::new(shape)
            .friction(friction)
            .restitution(restitution)
            .collision_groups(InteractionGroups::new(Group::GROUP_1, Group::ALL))
            .build();

        let col_handle = physics.insert_collider_with_parent(collider, body_handle);
        self.insert_collider(entity_id, col_handle);
        self.trimesh_pending.push(entity_id);
        self.synced_entities.insert(entity_id);
    }

    /// A fixed body holding a heightfield (#1219): the terrain's collider.
    /// Each cell is split from its (x0, z0) corner to its (x1, z1) one, as
    /// the terrain's mesh is, so the surface is the mesh's
    /// triangle for triangle; a contact's normal is held to what the
    /// neighbouring cells allow, so nothing rolling or walking over a cell
    /// edge is knocked up by it. A grid under 2 x 2
    /// makes no collider.
    pub fn register_static_heightfield(
        &mut self,
        entity_id: EntityId,
        physics: &mut PhysicsWorld,
        field: &crate::StaticHeightfield,
        friction: f32,
        restitution: f32,
    ) {
        let Some(shape) = heightfield_shape(entity_id, field) else {
            return;
        };
        self.register_static_heightfield_shape(
            entity_id,
            physics,
            shape,
            [field.width, field.depth],
            field.origin,
            friction,
            restitution,
        );
    }

    /// [`register_static_heightfield`](Self::register_static_heightfield)
    /// with its shape made already ([`heightfield_shape`], #1889: on a
    /// streamed tile's worker), `size` its width and depth.
    #[allow(clippy::too_many_arguments)]
    pub fn register_static_heightfield_shape(
        &mut self,
        entity_id: EntityId,
        physics: &mut PhysicsWorld,
        shape: SharedShape,
        size: [f32; 2],
        origin: [f32; 3],
        friction: f32,
        restitution: f32,
    ) {
        let [width, depth] = size;
        let body_handle = physics.insert_rigid_body(RigidBodyBuilder::fixed().build());
        self.body_map.insert(entity_id, body_handle);
        // A heightfield is centred on its collider; the terrain's grid
        // starts at `origin`
        let collider = ColliderBuilder::new(shape)
            .translation(vector![
                origin[0] + width * 0.5,
                origin[1],
                origin[2] + depth * 0.5
            ])
            .friction(friction)
            .restitution(restitution)
            .collision_groups(InteractionGroups::new(Group::GROUP_1, Group::ALL))
            .build();
        let col_handle = physics.insert_collider_with_parent(collider, body_handle);
        self.insert_collider(entity_id, col_handle);
        self.trimesh_pending.push(entity_id);
        self.synced_entities.insert(entity_id);
    }

    /// A fixed body holding the surface of a solid (#1674): triangles wound
    /// counter-clockwise from outside, met from there alone, a contact held
    /// to what the neighbouring faces allow ([`surface_shape`]). Triangles with two corners at one
    /// point are left out; a mesh of nothing else makes no collider.
    pub fn register_static_solid(
        &mut self,
        entity_id: EntityId,
        physics: &mut PhysicsWorld,
        vertices: Vec<[f32; 3]>,
        indices: Vec<[u32; 3]>,
        friction: f32,
        restitution: f32,
    ) {
        let points: Vec<Point<f32>> = vertices.into_iter().map(Point::from).collect();
        let Some(shape) = surface_shape(&points, &indices, false) else {
            return;
        };
        let body_handle = physics.insert_rigid_body(RigidBodyBuilder::fixed().build());
        self.body_map.insert(entity_id, body_handle);
        self.attach_trimesh(
            entity_id,
            physics,
            shape,
            body_handle,
            friction,
            restitution,
        );
    }

    /// Create a static rigid body for a trimesh entity and return its handle.
    /// Convenience method for registering static track geometry.
    pub fn register_static_trimesh(
        &mut self,
        entity_id: EntityId,
        physics: &mut PhysicsWorld,
        vertices: Vec<[f32; 3]>,
        indices: Vec<[u32; 3]>,
        friction: f32,
        restitution: f32,
    ) {
        let body = RigidBodyBuilder::fixed().build();
        let body_handle = physics.insert_rigid_body(body);
        self.body_map.insert(entity_id, body_handle);

        self.register_trimesh(
            entity_id,
            physics,
            vertices,
            indices,
            body_handle,
            friction,
            restitution,
        );
    }
}

// ----------------------------------------------------------------------
// Joint parameter plumbing
// ----------------------------------------------------------------------

/// `joint.type`; an unknown one is reported and is a hinge, the default.
fn joint_kind(jd: &ComponentView) -> JointKind {
    match jd.choice("type", JOINT_TYPES, "hinge") {
        "prismatic" | "slider" => JointKind::Prismatic,
        "spherical" | "ball" => JointKind::Spherical,
        "fixed" => JointKind::Fixed,
        _ => JointKind::Hinge,
    }
}

/// Motor and limit settings as last put on a joint (radians / metres).
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct JointParams {
    axis: usize,
    motor: Option<Motor>,
    limits: Option<[f32; 2]>,
}

impl JointParams {
    fn apply(&self, joint: &mut Joint) {
        joint.axis = self.axis;
        joint.motor = self.motor;
        joint.limits = self.limits;
    }
}

fn read_joint_params(jd: &ComponentView, kind: JointKind) -> JointParams {
    if kind == JointKind::Fixed {
        return JointParams {
            axis: 0,
            motor: None,
            limits: None,
        };
    }
    let axis = match kind {
        JointKind::Spherical => match jd.choice("motor_axis", &["x", "y", "z"], "x") {
            "y" => 1,
            "z" => 2,
            _ => 0,
        },
        _ => 0,
    };
    // An angle is authored in degrees
    let angular = kind != JointKind::Prismatic;
    let unit = if angular {
        std::f32::consts::PI / 180.0
    } else {
        1.0
    };
    let target = jd.f32("motor_target", 0.0) * unit;
    let stiffness = jd.f32("motor_stiffness", 0.0).max(0.0);
    let damping = jd.f32("motor_damping", 0.0).max(0.0);
    let max_force = jd.f32("motor_max_force", 0.0).max(0.0);
    let force_based =
        jd.choice("motor_model", &["acceleration", "force"], "acceleration") == "force";
    let motor = (stiffness > 0.0 || damping > 0.0).then_some(Motor {
        target,
        stiffness,
        damping,
        max_force: if max_force > 0.0 { max_force } else { f32::MAX },
        force_based,
    });
    // `[min, max]`; min >= max means free, so only the shape is reported
    let limits = jd
        .raw("limits")
        .and_then(|v| {
            let pair = v
                .as_array()
                .filter(|a| a.len() >= 2)
                .and_then(|a| Some([toml_f32(&a[0])?, toml_f32(&a[1])?]));
            if pair.is_none() {
                jd.report("limits", || {
                    Diagnostic::error(
                        codes::BAD_TYPE,
                        format!("expected 2 numbers, [min, max], got {v}"),
                    )
                    .hint("the joint is left free")
                });
            }
            pair
        })
        .map(|l| [l[0] * unit, l[1] * unit])
        .filter(|l| l[0] < l[1]);
    JointParams {
        axis,
        motor,
        limits,
    }
}

// ----------------------------------------------------------------------
// Small conversions
// ----------------------------------------------------------------------

/// Column-major `[col][row]` matrix of a rigid pose, matching `Transform::to_matrix`.
pub(crate) fn iso_to_mat4(iso: &Isometry<f32>) -> [[f32; 4]; 4] {
    let m = iso.to_homogeneous();
    let mut out = [[0.0f32; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            out[c][r] = m[(r, c)];
        }
    }
    out
}

fn quat_to_na(q: [f32; 4]) -> na::UnitQuaternion<f32> {
    // Renormalise: matrix-extracted quaternions are off unit by a few ulps,
    // and the solver assumes exact unit rotations.
    na::UnitQuaternion::new_normalize(na::Quaternion::new(q[3], q[0], q[1], q[2]))
}

fn na_to_quat(q: &na::UnitQuaternion<f32>) -> [f32; 4] {
    [q.i, q.j, q.k, q.w]
}

fn normalize_or_x(v: [f32; 3]) -> [f32; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len < 1e-6 {
        [1.0, 0.0, 0.0]
    } else {
        [v[0] / len, v[1] / len, v[2] / len]
    }
}

/// Lift so the body centre sits at the sprite's visual centre: with
/// `anchor_y = 0` (bottom-anchored) the centre is `height / 2` above the
/// entity position. `sync_from_physics` reverses it.
fn sprite_anchor_offset_y(world: &FlintWorld, id: EntityId) -> f32 {
    let sprite = world.view(id, SPRITE);
    if !sprite.exists() {
        return 0.0;
    }
    (0.5 - sprite.f32("anchor_y", 0.0)) * sprite.f32("height", 1.0)
}

/// Collider pose relative to the body: bounds centre + `collider.offset`,
/// both points in the entity's frame and so stretched by its world
/// `scale`, rotated by `collider.rotation` (Euler degrees). `None` when
/// identity.
fn collider_local_isometry(
    bounds: &ComponentView,
    col: &ComponentView,
    scale: [f32; 3],
) -> Option<Isometry<f32>> {
    let bounds_center = compute_bounds_center(bounds).unwrap_or([0.0, 0.0, 0.0]);
    let offset = col.vec3("offset", [0.0; 3]);
    let rotation = col.vec3("rotation", [0.0; 3]);

    let t = [
        (bounds_center[0] + offset[0]) * scale[0],
        (bounds_center[1] + offset[1]) * scale[1],
        (bounds_center[2] + offset[2]) * scale[2],
    ];
    let identity = t.iter().all(|c| c.abs() <= f32::EPSILON)
        && rotation.iter().all(|c| c.abs() <= f32::EPSILON);
    if identity {
        return None;
    }
    let q = quat_to_na(euler_deg_to_quat(rotation[0], rotation[1], rotation[2]));
    Some(Isometry::from_parts(
        na::Vector3::new(t[0], t[1], t[2]).into(),
        q,
    ))
}

/// An entity's `rigidbody.mass`, the body's whole mass in kilograms
/// (#1762). None, zero or a negative one is reported and weighs the
/// default 1 kg: nothing can push a body of no mass.
fn body_mass(world: &FlintWorld, id: EntityId, rb: &ComponentView) -> f32 {
    let mass = rb.f32("mass", 1.0);
    if mass.is_finite() && mass > 0.0 {
        return mass;
    }
    tracing::warn!(
        "rigidbody.mass = {mass} on {}: a body needs a mass over 0 kg; it weighs 1 kg",
        world.get_name(id).unwrap_or("?")
    );
    1.0
}

/// `mass` as a solid sphere 0.2 m across the middle (I = 2/5 m r^2) at
/// `centre`, in the body's frame: for a body with no collider, or a shape
/// with no volume.
fn sphere_mass(centre: Vector<f32>, mass: f32) -> MassProperties {
    let inertia = 0.4 * mass * 0.2 * 0.2;
    MassProperties::new(centre.into(), mass, vector![inertia, inertia, inertia])
}

/// `mass` spread through a collider's shape, in the body's frame: the
/// shape's centre and its inertia at that mass. A shape with no volume
/// (a flat mesh) holds it as a small sphere at its place.
fn mass_in_shape(collider: &Collider, mass: f32) -> MassProperties {
    let local = collider.position_wrt_parent().copied().unwrap_or_default();
    let mut props = collider.shape().mass_properties(1.0);
    if !(props.mass().is_finite() && props.mass() > 1e-9) {
        return sphere_mass(local.translation.vector, mass);
    }
    props.set_mass(mass, true);
    props.transform_by(&local)
}

/// The lengths of an entity's world matrix's axes: what its collider and
/// joint anchors are stretched by. `[1, 1, 1]` for an entity with no
/// transform.
fn world_scale(world: &FlintWorld, id: EntityId) -> [f32; 3] {
    world
        .get_world_matrix(id)
        .map(|m| unit_snapped(mat4_scale(&m)))
        .unwrap_or([1.0; 3])
}

/// A scale whose axes are 1 to rounding (a rotated unscaled matrix's
/// columns are a few ulps off) read as exactly 1, so an unscaled entity's
/// shapes and anchors are the bits they were before scale was applied.
fn unit_snapped(s: [f32; 3]) -> [f32; 3] {
    s.map(|k| if (k - 1.0).abs() <= 1e-6 { 1.0 } else { k })
}

/// [`PhysicsSync::groups_of`] against `layers`.
fn groups_in(layers: &CollisionLayers, col: &ComponentView) -> InteractionGroups {
    let on_default = LayerMask::from_bits(1);
    let membership = match col.opt_str("layer") {
        None => on_default,
        Some(name) => layers.bit(name).unwrap_or_else(|| {
            col.report("layer", || unknown_layer(layers, name, LayerUse::Layer));
            on_default
        }),
    };
    InteractionGroups::new(membership.group(), mask_of(layers, col).group())
}

fn unknown_layer(layers: &CollisionLayers, name: &str, used: LayerUse) -> Diagnostic {
    let names: Vec<&str> = layers.names().collect();
    collision_layers::unknown_layer(name, &names, used)
}

fn mask_of(layers: &CollisionLayers, col: &ComponentView) -> LayerMask {
    let Some(value) = col.raw("mask") else {
        return LayerMask::ALL;
    };
    let Some(items) = value.as_array() else {
        col.report("mask", || {
            Diagnostic::error(
                codes::BAD_TYPE,
                format!("expected a list of layer names, got {}", value.type_str()),
            )
            .hint("mask = [\"default\", \"player\"]; it meets every layer")
        });
        return LayerMask::ALL;
    };
    let mut bits = 0;
    for (i, item) in items.iter().enumerate() {
        let field = format!("mask[{i}]");
        match item.as_str() {
            Some(name) => match layers.bit(name) {
                Some(bit) => bits |= bit.bits(),
                None => col.report(&field, || unknown_layer(layers, name, LayerUse::Mask)),
            },
            None => col.report(&field, || {
                Diagnostic::error(
                    codes::BAD_TYPE,
                    format!("expected a layer name, got {}", item.type_str()),
                )
            }),
        }
    }
    LayerMask::from_bits(bits)
}

/// An entity's `transform.scale` as written, and each ancestor's, nearest
/// first, with their stamps: what a collider's scale is checked against
/// (#1221).
fn scale_chain(world: &FlintWorld, id: EntityId) -> Vec<ChainLink> {
    let mut chain = Vec::new();
    let mut cur = Some(id);
    while let Some(e) = cur {
        chain.push(ChainLink {
            id: e,
            stamp: world.write_stamp(e).unwrap_or(0),
            scale: raw_scale(world, e).cloned(),
        });
        cur = world.get_parent(e);
    }
    chain
}

/// Bring `chain` up to the entity's [`scale_chain`]: `true` when the
/// entities and their scales are as they were (only stamps moved, taken
/// in place), `false` when it was made again.
fn refresh_chain(world: &FlintWorld, id: EntityId, chain: &mut Vec<ChainLink>) -> bool {
    let mut cur = Some(id);
    let mut i = 0;
    while let Some(e) = cur {
        match chain.get_mut(i) {
            Some(link) if link.id == e && raw_scale(world, e) == link.scale.as_ref() => {
                link.stamp = world.write_stamp(e).unwrap_or(0);
            }
            _ => {
                *chain = scale_chain(world, id);
                return false;
            }
        }
        i += 1;
        cur = world.get_parent(e);
    }
    if i != chain.len() {
        *chain = scale_chain(world, id);
        return false;
    }
    true
}

fn raw_scale(world: &FlintWorld, id: EntityId) -> Option<&toml::Value> {
    world.get_components(id)?.get(comp::TRANSFORM)?.get("scale")
}

/// Two scale factors the same, to a part in a thousand.
fn close(a: f32, b: f32) -> bool {
    (a - b).abs() <= 1e-3 * a.abs().max(b.abs()).max(1.0)
}

fn is_uniform(s: [f32; 3]) -> bool {
    close(s[0], s[1]) && close(s[1], s[2])
}

/// Compute the center offset of a bounds component
fn compute_bounds_center(bounds: &ComponentView) -> Option<[f32; 3]> {
    let min = bounds.opt_vec3("min")?;
    let max = bounds.opt_vec3("max")?;
    Some([
        (min[0] + max[0]) / 2.0,
        (min[1] + max[1]) / 2.0,
        (min[2] + max[2]) / 2.0,
    ])
}

/// A terrain's heightfield shape (#1219): every cell split as the chunk
/// mesh is. `None` (warned) for a grid that makes
/// none. It needs no world, so a streamed tile's is made on its worker
/// thread (#1889).
pub fn heightfield_shape(
    entity_id: EntityId,
    field: &crate::StaticHeightfield,
) -> Option<SharedShape> {
    let crate::StaticHeightfield {
        columns,
        rows,
        ref heights,
        width,
        depth,
        origin: _,
    } = *field;
    if columns < 2 || rows < 2 || heights.len() != columns * rows {
        tracing::warn!(
            "heightfield for entity {entity_id:?}: {columns} x {rows} samples \
                 ({} heights) make no collider",
            heights.len()
        );
        return None;
    }
    HeightField::new(columns, rows, heights, width, depth)
        .map(|field| SharedShape::new(Shape::HeightField(field)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn vec3_value(v: [f64; 3]) -> toml::Value {
        toml::Value::Array(v.iter().map(|c| toml::Value::Float(*c)).collect())
    }

    fn set_transform(world: &mut FlintWorld, id: EntityId, pos: [f64; 3]) {
        let mut t = toml::map::Map::new();
        t.insert("position".into(), vec3_value(pos));
        world
            .set_component(id, "transform", toml::Value::Table(t))
            .unwrap();
    }

    fn set_body(world: &mut FlintWorld, id: EntityId, body_type: &str) {
        let mut t = toml::map::Map::new();
        t.insert("body_type".into(), toml::Value::String(body_type.into()));
        world
            .set_component(id, "rigidbody", toml::Value::Table(t))
            .unwrap();
    }

    fn set_collider(world: &mut FlintWorld, id: EntityId, shape: &str, size: [f64; 3]) {
        let mut t = toml::map::Map::new();
        t.insert("shape".into(), toml::Value::String(shape.into()));
        t.insert("size".into(), vec3_value(size));
        world
            .set_component(id, "collider", toml::Value::Table(t))
            .unwrap();
    }

    #[test]
    fn test_sync_static_body() {
        let mut flint_world = FlintWorld::new();
        let id = flint_world.spawn("floor").unwrap();
        set_transform(&mut flint_world, id, [0.0, 0.0, 0.0]);
        set_body(&mut flint_world, id, "static");
        set_collider(&mut flint_world, id, "box", [20.0, 0.2, 20.0]);

        let mut physics = PhysicsWorld::new();
        let mut sync = PhysicsSync::new();

        sync.sync_to_physics(&flint_world, &mut physics);

        assert!(sync.body_map.contains_key(&id));
        assert!(sync.collider_map.contains_key(&id));
        assert_eq!(physics.rigid_body_set.len(), 1);
        assert_eq!(physics.collider_set.len(), 1);
    }

    #[test]
    fn test_sync_dynamic_body_falls() {
        let mut flint_world = FlintWorld::new();
        let id = flint_world.spawn("ball").unwrap();
        set_transform(&mut flint_world, id, [0.0, 10.0, 0.0]);
        set_body(&mut flint_world, id, "dynamic");
        set_collider(&mut flint_world, id, "sphere", [1.0, 1.0, 1.0]);

        let mut physics = PhysicsWorld::new();
        let mut sync = PhysicsSync::new();

        sync.sync_to_physics(&flint_world, &mut physics);

        // Step physics
        for _ in 0..60 {
            physics.step(1.0 / 60.0);
        }

        // Sync back
        sync.sync_from_physics(&mut flint_world, &physics);

        // Check the transform was updated (ball should have fallen)
        let transform = flint_world.get_transform(id).unwrap();
        assert!(transform.position.y < 10.0);
        assert!(
            transform.rotation_quat.is_some(),
            "rotation is written back"
        );
    }

    #[test]
    fn child_of_parent_body_simulates_in_world_space() {
        let mut world = FlintWorld::new();
        let parent = world.spawn("rig").unwrap();
        set_transform(&mut world, parent, [10.0, 0.0, 0.0]);
        let child = world.spawn("bob").unwrap();
        set_transform(&mut world, child, [0.0, 5.0, 0.0]);
        set_body(&mut world, child, "dynamic");
        set_collider(&mut world, child, "sphere", [1.0, 1.0, 1.0]);
        world.set_parent(child, parent).unwrap();

        let mut physics = PhysicsWorld::new();
        let mut sync = PhysicsSync::new();
        sync.sync_to_physics(&world, &mut physics);

        let body = physics.get_rigid_body(sync.body_map[&child]).unwrap();
        let t = body.translation();
        assert!(
            (t.x - 10.0).abs() < 1e-5 && (t.y - 5.0).abs() < 1e-5,
            "{t:?}"
        );

        for _ in 0..30 {
            physics.step(1.0 / 60.0);
        }
        sync.sync_from_physics(&mut world, &physics);

        let local = world.get_transform(child).unwrap();
        assert!(local.position.x.abs() < 1e-4, "local x stays 0: {local:?}");
        assert!(local.position.y < 5.0, "local y falls: {local:?}");
        let wp = world.get_world_position(child).unwrap();
        assert!(
            (wp.x - 10.0).abs() < 1e-4,
            "world x keeps parent offset: {wp:?}"
        );
    }

    #[test]
    fn child_under_a_bare_group_keeps_the_rig_offset() {
        let mut world = FlintWorld::new();
        let rig = world.spawn("rig").unwrap();
        set_transform(&mut world, rig, [10.0, 0.0, 0.0]);
        let group = world.spawn("group").unwrap();
        world.set_parent(group, rig).unwrap();
        let child = world.spawn("bob").unwrap();
        set_transform(&mut world, child, [0.0, 5.0, 0.0]);
        set_body(&mut world, child, "dynamic");
        set_collider(&mut world, child, "sphere", [1.0, 1.0, 1.0]);
        world.set_parent(child, group).unwrap();

        let mut physics = PhysicsWorld::new();
        let mut sync = PhysicsSync::new();
        sync.sync_to_physics(&world, &mut physics);
        let t = *physics
            .get_rigid_body(sync.body_map[&child])
            .unwrap()
            .translation();
        assert!(
            (t.x - 10.0).abs() < 1e-5 && (t.y - 5.0).abs() < 1e-5,
            "{t:?}"
        );

        for _ in 0..30 {
            physics.step(1.0 / 60.0);
        }
        sync.sync_from_physics(&mut world, &physics);

        let local = world.get_transform(child).unwrap();
        assert!(local.position.x.abs() < 1e-4, "local x stays 0: {local:?}");
        assert!(local.position.y < 5.0, "local y falls: {local:?}");
    }

    #[test]
    fn kinematic_body_honours_rotation_quat_and_parent() {
        let mut world = FlintWorld::new();
        let parent = world.spawn("root").unwrap();
        let mut t = toml::map::Map::new();
        t.insert("position".into(), vec3_value([0.0, 0.0, 0.0]));
        t.insert("rotation".into(), vec3_value([0.0, 90.0, 0.0]));
        world
            .set_component(parent, "transform", toml::Value::Table(t))
            .unwrap();

        let child = world.spawn("arm").unwrap();
        let q = flint_core::euler_deg_to_quat(0.0, 0.0, 30.0);
        let mut t = toml::map::Map::new();
        t.insert("position".into(), vec3_value([2.0, 0.0, 0.0]));
        t.insert(
            "rotation_quat".into(),
            toml::Value::Array(q.iter().map(|c| toml::Value::Float(*c as f64)).collect()),
        );
        world
            .set_component(child, "transform", toml::Value::Table(t))
            .unwrap();
        set_body(&mut world, child, "kinematic");
        set_collider(&mut world, child, "box", [1.0, 1.0, 1.0]);
        world.set_parent(child, parent).unwrap();

        let mut physics = PhysicsWorld::new();
        let mut sync = PhysicsSync::new();
        sync.sync_to_physics(&world, &mut physics);
        sync.update_kinematic_bodies(&world, &mut physics, 0, 1.0);
        physics.step(1.0 / 60.0);

        let body = physics.get_rigid_body(sync.body_map[&child]).unwrap();
        let t = body.translation();
        // Parent yaw 90° sends local +X to world -Z
        assert!(t.x.abs() < 1e-4 && (t.z + 2.0).abs() < 1e-4, "{t:?}");
        let expected = flint_core::quat_mul(&flint_core::euler_deg_to_quat(0.0, 90.0, 0.0), &q);
        let got = na_to_quat(body.rotation());
        let dot: f32 = (0..4).map(|i| expected[i] * got[i]).sum();
        assert!(dot.abs() > 0.9999, "rotation {got:?} vs {expected:?}");
    }

    #[test]
    fn collider_rotation_offset_lays_cylinder_on_its_side() {
        let mut world = FlintWorld::new();
        let id = world.spawn("wheel").unwrap();
        set_transform(&mut world, id, [0.0, 1.0, 0.0]);
        set_body(&mut world, id, "static");
        let mut t = toml::map::Map::new();
        t.insert("shape".into(), toml::Value::String("cylinder".into()));
        t.insert("size".into(), vec3_value([1.0, 0.4, 0.0]));
        t.insert("rotation".into(), vec3_value([0.0, 0.0, 90.0]));
        t.insert("offset".into(), vec3_value([0.0, 0.5, 0.0]));
        world
            .set_component(id, "collider", toml::Value::Table(t))
            .unwrap();

        let mut physics = PhysicsWorld::new();
        let mut sync = PhysicsSync::new();
        sync.sync_to_physics(&world, &mut physics);
        let col = physics.collider_set.get(sync.collider_map[&id]).unwrap();
        assert!(col.shape().as_cylinder().is_some());
        let pos = col.position();
        assert!((pos.translation.y - 1.5).abs() < 1e-5);
        // The cylinder's Y axis now points along world X
        let axis = pos.rotation * na::Vector3::y();
        assert!(axis.x.abs() > 0.999, "{axis:?}");
    }
}
