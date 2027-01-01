//! What a collider is shaped like: Flint's own description of it, which
//! Box3D's geometry is made from (`solver`) and every query is answered
//! against (`query`, `distance`).
//!
//! Convex: a ball, a box, an upright capsule or cylinder, a hull. Hollow: a
//! triangle mesh or a grid of heights, met a triangle at a time.

use super::convert::{b_vec, point_of, vec_of};
use super::mass::MassProperties;
use super::math::{Isometry, Point, Real, Vector};
use super::query::Aabb;
use box3d_rust::distance::{make_proxy, ShapeProxy};
use box3d_rust::height_field::{create_height_field, HeightFieldData, HeightFieldDef};
use box3d_rust::hull::{
    clone_and_transform_hull, compute_hull_mass, create_cylinder, create_hull, make_box_hull,
    HullData,
};
use box3d_rust::math_functions::{Transform, Vec3, TRANSFORM_IDENTITY, VEC3_ONE, VEC3_ZERO};
use box3d_rust::mesh::{create_mesh, MeshData, MeshDef};
use std::borrow::Cow;
use std::ops::{ControlFlow, Deref};
use std::sync::{Arc, OnceLock};

/// Sides of the prism a cylinder is simulated as: the most Box3D takes. It
/// dips 0.5% of the radius between two corners.
pub(crate) const CYLINDER_SIDES: usize = 32;
/// A box thinner than this, half way through, is simulated this thick: a
/// hull needs a volume.
const THINNEST: Real = 1.0e-3;
/// The vertices a hull of many points is simplified to, tried in turn:
/// Box3D's hulls have 128 edges at most, which one of nothing but triangles
/// has at 44 vertices.
const HULL_VERTICES: [i32; 4] = [64, 44, 32, 16];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ball {
    pub radius: Real,
}

impl Ball {
    pub fn new(radius: Real) -> Self {
        Self { radius }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cuboid {
    pub half_extents: Vector<Real>,
}

impl Cuboid {
    pub fn new(half_extents: Vector<Real>) -> Self {
        Self { half_extents }
    }
}

/// Upright: its segment runs along Y.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Capsule {
    half_height: Real,
    pub radius: Real,
}

impl Capsule {
    pub fn new_y(half_height: Real, radius: Real) -> Self {
        Self {
            half_height,
            radius,
        }
    }

    /// Half the segment between the two round ends' centres.
    pub fn half_height(&self) -> Real {
        self.half_height
    }
}

/// Upright: its axis is Y.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    pub half_height: Real,
    pub radius: Real,
}

impl Cylinder {
    pub fn new(half_height: Real, radius: Real) -> Self {
        Self {
            half_height,
            radius,
        }
    }

    /// The prism's corners.
    fn corners(&self) -> [Vec3; 2 * CYLINDER_SIDES] {
        static TURNS: OnceLock<[(Real, Real); CYLINDER_SIDES]> = OnceLock::new();
        let turns = TURNS.get_or_init(|| {
            std::array::from_fn(|i| {
                let a = std::f32::consts::TAU * i as Real / CYLINDER_SIDES as Real;
                (a.cos(), a.sin())
            })
        });
        std::array::from_fn(|i| {
            let (c, s) = turns[i / 2];
            Vec3 {
                x: self.radius * c,
                y: if i % 2 == 0 {
                    -self.half_height
                } else {
                    self.half_height
                },
                z: self.radius * s,
            }
        })
    }
}

/// The hull of some points.
#[derive(Clone, Debug)]
pub struct ConvexPolyhedron {
    hull: HullData,
}

impl ConvexPolyhedron {
    /// `None` when the points make no hull: fewer than four, or all on one
    /// plane.
    pub fn from_points(points: &[Point<Real>]) -> Option<Self> {
        let points: Vec<Vec3> = points.iter().map(|p| b_vec(&p.coords)).collect();
        HULL_VERTICES
            .into_iter()
            .find_map(|most| create_hull(&points, most))
            .map(|hull| Self { hull })
    }

    pub fn points(&self) -> Vec<Point<Real>> {
        self.hull.points.iter().map(|p| point_of(*p)).collect()
    }

    /// Each edge once, as the places of its two ends in `points`.
    pub fn edges(&self) -> Vec<[usize; 2]> {
        let edges = &self.hull.edges;
        edges
            .iter()
            .enumerate()
            .filter(|(i, e)| *i < e.twin as usize)
            .map(|(_, e)| [e.origin as usize, edges[e.twin as usize].origin as usize])
            .collect()
    }

    /// Each face's plane: its outward normal and its distance along it.
    pub(crate) fn planes(&self) -> impl Iterator<Item = (Vector<Real>, Real)> + '_ {
        self.hull
            .planes
            .iter()
            .map(|p| (vec_of(p.normal), p.offset))
    }
}

/// A surface of triangles.
#[derive(Clone, Debug)]
pub struct TriMesh {
    /// Shared with the world: one copy, however many colliders have it
    pub(crate) data: Arc<MeshData>,
    two_sided: bool,
}

impl TriMesh {
    /// The surface of a solid, its triangles wound counter-clockwise from
    /// outside and met from there alone: a body the surface has passed is
    /// not held by its back. The edges between triangles are known, so
    /// nothing that rolls or slides over one is knocked by it.
    pub fn one_sided(points: &[Point<Real>], triangles: &[[u32; 3]]) -> Option<Self> {
        Self::make(points, triangles, false)
    }

    /// A sheet met from both sides, its edges each triangle's own.
    pub fn two_sided(points: &[Point<Real>], triangles: &[[u32; 3]]) -> Option<Self> {
        Self::make(points, triangles, true)
    }

    fn make(points: &[Point<Real>], triangles: &[[u32; 3]], two_sided: bool) -> Option<Self> {
        let mut indices = Vec::with_capacity(triangles.len() * if two_sided { 6 } else { 3 });
        let known = |t: &&[u32; 3]| t.iter().all(|&i| (i as usize) < points.len());
        for t in triangles.iter().filter(known) {
            let [a, b, c] = t.map(|i| i as i32);
            indices.extend([a, b, c]);
            // Box3D's triangles are met from their front alone: a sheet has
            // one facing each way
            if two_sided {
                indices.extend([a, c, b]);
            }
        }
        let data = create_mesh(
            &MeshDef {
                vertices: points.iter().map(|p| b_vec(&p.coords)).collect(),
                indices,
                weld_vertices: !two_sided,
                weld_tolerance: 1.0e-5,
                identify_edges: !two_sided,
                use_median_split: false,
                ..Default::default()
            },
            None,
        )?;
        (data.triangle_count > 0).then(|| Self {
            data: Arc::new(data),
            two_sided,
        })
    }

    /// Every triangle's corners: a sheet's once, not once for each side.
    pub fn triangles(&self) -> impl Iterator<Item = [Point<Real>; 3]> + '_ {
        self.indices()
            .map(|t| t.map(|i| point_of(self.data.vertices[i as usize])))
    }

    /// Every triangle as the places of its corners.
    pub fn indices(&self) -> impl Iterator<Item = [u32; 3]> + '_ {
        self.data
            .triangles
            .iter()
            .map(|t| [t.index1, t.index2, t.index3].map(|i| i as u32))
            .filter(move |&[a, b, c]| {
                // Of a sheet's two that share their corners, the one that
                // goes up from its lowest
                !self.two_sided || {
                    let (x, y) = if a < b && a < c {
                        (b, c)
                    } else if b < c {
                        (c, a)
                    } else {
                        (a, b)
                    };
                    x < y
                }
            })
    }

    pub fn vertices(&self) -> Vec<Point<Real>> {
        self.data.vertices.iter().map(|v| point_of(*v)).collect()
    }

    /// The surface moved and turned, for one with a place of its own on a
    /// body: Box3D's meshes lie along their body's axes.
    pub(crate) fn placed(&self, pose: &Isometry<Real>) -> Option<Arc<MeshData>> {
        let points: Vec<_> = self
            .data
            .vertices
            .iter()
            .map(|v| pose * point_of(*v))
            .collect();
        let triangles: Vec<_> = self.indices().collect();
        Self::make(&points, &triangles, self.two_sided).map(|s| s.data)
    }
}

/// Heights on a grid, centred on its middle in x and z, each cell split
/// from its (x0, z0) corner to its (x1, z1) one.
#[derive(Clone, Debug)]
pub struct HeightField {
    /// Box3D's grid splits its cells along the other diagonal, so it is
    /// given this one turned a quarter about Y (`host_pose`): its rows are
    /// this one's columns, and its columns this one's rows from the far end.
    pub(crate) data: Arc<HeightFieldData>,
    size: [Real; 2],
}

impl HeightField {
    /// `heights` row by row (each row along x, the rows along z), over
    /// `width` by `depth`. `None` for a grid under 2 x 2.
    pub fn new(
        columns: usize,
        rows: usize,
        heights: &[Real],
        width: Real,
        depth: Real,
    ) -> Option<Self> {
        if columns < 2 || rows < 2 || heights.len() != columns * rows {
            return None;
        }
        if !(width > 0.0 && depth > 0.0) || heights.iter().any(|h| !h.is_finite()) {
            return None;
        }
        let low = heights.iter().copied().fold(Real::INFINITY, Real::min);
        let high = heights.iter().copied().fold(Real::NEG_INFINITY, Real::max);
        let mut turned = Vec::with_capacity(heights.len());
        for column in 0..columns {
            for row in (0..rows).rev() {
                turned.push(heights[row * columns + column]);
            }
        }
        // Box3D keeps a height as the step of 65,535 below it: half a step
        // up makes that the nearest
        let half_step = (high - low).max(0.0) / u16::MAX as Real * 0.5;
        for h in &mut turned {
            *h += half_step;
        }
        let mut data = create_height_field(&HeightFieldDef {
            heights: turned,
            scale: Vec3 {
                x: depth / (rows - 1) as Real,
                y: 1.0,
                z: width / (columns - 1) as Real,
            },
            count_x: rows as i32,
            count_z: columns as i32,
            global_minimum_height: low,
            global_maximum_height: high,
            ..Default::default()
        });
        // A ground may be one tile of many: what rolls off its border rolls
        // onto the next, not over an edge
        data.seamless = true;
        Some(Self {
            data: Arc::new(data),
            size: [width, depth],
        })
    }

    /// Samples along x.
    pub fn columns(&self) -> usize {
        self.data.row_count as usize
    }

    /// Samples along z.
    pub fn rows(&self) -> usize {
        self.data.column_count as usize
    }

    /// The grid Box3D holds, in this one's frame.
    pub(crate) fn host_pose(&self) -> Isometry<Real> {
        let [width, depth] = self.size;
        Isometry::new(
            Vector::new(-width * 0.5, 0.0, depth * 0.5),
            Vector::y() * std::f32::consts::FRAC_PI_2,
        )
    }

    /// One sample, where it is.
    pub fn sample(&self, column: usize, row: usize) -> Point<Real> {
        let rows = self.rows();
        let d = &self.data;
        let height = d.compressed_heights[column * rows + (rows - 1 - row)];
        Point::new(
            d.scale.z * column as Real - self.size[0] * 0.5,
            d.min_height + d.height_scale * height as Real,
            d.scale.x * row as Real - self.size[1] * 0.5,
        )
    }

    /// A cell's two triangles, each wound counter-clockwise from above.
    pub fn triangles_at(&self, column: usize, row: usize) -> [[Point<Real>; 3]; 2] {
        let a = self.sample(column, row);
        let b = self.sample(column + 1, row);
        let c = self.sample(column + 1, row + 1);
        let d = self.sample(column, row + 1);
        [[a, c, b], [a, d, c]]
    }

    /// The cells a span of x or z reaches: `along` 0 for columns, 1 for
    /// rows.
    fn cells(&self, along: usize, from: Real, to: Real) -> Option<(usize, usize)> {
        let (count, step) = match along {
            0 => (self.columns(), self.data.scale.z),
            _ => (self.rows(), self.data.scale.x),
        };
        let last = count as Real - 2.0;
        let half = self.size[along] * 0.5;
        let (a, b) = ((from + half) / step, (to + half) / step);
        if b < 0.0 || a > last + 1.0 {
            return None;
        }
        Some((
            a.floor().clamp(0.0, last) as usize,
            b.floor().clamp(0.0, last) as usize,
        ))
    }
}

/// A collider's shape.
#[derive(Clone, Debug)]
pub enum Shape {
    Ball(Ball),
    Cuboid(Cuboid),
    Capsule(Capsule),
    Cylinder(Cylinder),
    /// A pointer, so a box isn't the size of a hull
    ConvexPolyhedron(Box<ConvexPolyhedron>),
    TriMesh(TriMesh),
    HeightField(HeightField),
}

impl From<Ball> for Shape {
    fn from(shape: Ball) -> Self {
        Self::Ball(shape)
    }
}

impl From<Cuboid> for Shape {
    fn from(shape: Cuboid) -> Self {
        Self::Cuboid(shape)
    }
}

impl From<Capsule> for Shape {
    fn from(shape: Capsule) -> Self {
        Self::Capsule(shape)
    }
}

impl From<Cylinder> for Shape {
    fn from(shape: Cylinder) -> Self {
        Self::Cylinder(shape)
    }
}

impl Shape {
    pub fn as_ball(&self) -> Option<&Ball> {
        match self {
            Self::Ball(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_cuboid(&self) -> Option<&Cuboid> {
        match self {
            Self::Cuboid(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_capsule(&self) -> Option<&Capsule> {
        match self {
            Self::Capsule(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_cylinder(&self) -> Option<&Cylinder> {
        match self {
            Self::Cylinder(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_convex_polyhedron(&self) -> Option<&ConvexPolyhedron> {
        match self {
            Self::ConvexPolyhedron(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_trimesh(&self) -> Option<&TriMesh> {
        match self {
            Self::TriMesh(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_heightfield(&self) -> Option<&HeightField> {
        match self {
            Self::HeightField(s) => Some(s),
            _ => None,
        }
    }

    /// Whether it is solid all through, and so can be moved by the
    /// simulation and asked with.
    pub fn is_convex(&self) -> bool {
        !matches!(self, Self::TriMesh(_) | Self::HeightField(_))
    }

    /// Its bounds in its own frame.
    pub fn compute_local_aabb(&self) -> Aabb {
        let about = |h: Vector<Real>| Aabb::new(Point::from(-h), Point::from(h));
        match self {
            Self::Ball(s) => about(Vector::repeat(s.radius)),
            Self::Cuboid(s) => about(s.half_extents),
            Self::Capsule(s) => about(Vector::new(s.radius, s.half_height + s.radius, s.radius)),
            Self::Cylinder(s) => about(Vector::new(s.radius, s.half_height, s.radius)),
            Self::ConvexPolyhedron(s) => Aabb::of(s.hull.aabb),
            Self::TriMesh(s) => Aabb::of(s.data.bounds),
            Self::HeightField(s) => {
                let a = s.data.aabb;
                let [width, depth] = s.size;
                Aabb::new(
                    Point::new(-width * 0.5, a.lower_bound.y, -depth * 0.5),
                    Point::new(width * 0.5, a.upper_bound.y, depth * 0.5),
                )
            }
        }
    }

    /// Its bounds where it stands.
    pub fn compute_aabb(&self, pose: &Isometry<Real>) -> Aabb {
        let about = |c: Point<Real>, h: Vector<Real>| Aabb::new(c - h, c + h);
        let centre = Point::from(pose.translation.vector);
        match self {
            Self::Ball(s) => about(centre, Vector::repeat(s.radius)),
            Self::Capsule(s) => {
                let end = (pose.rotation * Vector::y() * s.half_height).abs();
                about(centre, end.add_scalar(s.radius))
            }
            Self::Cylinder(s) => {
                let axis = pose.rotation * Vector::y();
                // A disc reaches sqrt(1 - a²) of its radius along an axis
                // its own makes `a` with
                let disc = axis.map(|a| (1.0 - a * a).max(0.0).sqrt() * s.radius);
                about(centre, axis.abs() * s.half_height + disc)
            }
            Self::ConvexPolyhedron(s) => {
                let r = pose.rotation.to_rotation_matrix();
                let (mut low, mut high) = (
                    Vector::repeat(Real::INFINITY),
                    Vector::repeat(Real::NEG_INFINITY),
                );
                for p in &s.hull.points {
                    let at = r * vec_of(*p);
                    low = low.inf(&at);
                    high = high.sup(&at);
                }
                Aabb::new(centre + low, centre + high)
            }
            _ => self.compute_local_aabb().transform_by(pose),
        }
    }

    /// The mass of a solid of `density`, its centre and its inertia. A
    /// mesh's and a grid's is nothing: they are surfaces.
    pub fn mass_properties(&self, density: Real) -> MassProperties {
        let origin = Point::origin();
        match self {
            Self::Ball(s) => {
                let r2 = s.radius * s.radius;
                let mass = density * std::f32::consts::PI * 4.0 / 3.0 * r2 * s.radius;
                MassProperties::new(origin, mass, Vector::repeat(0.4 * mass * r2))
            }
            Self::Cuboid(s) => {
                let h = s.half_extents;
                let mass = density * 8.0 * h.x * h.y * h.z;
                let sq = h.component_mul(&h);
                let inertia = Vector::new(sq.y + sq.z, sq.x + sq.z, sq.x + sq.y) * (mass / 3.0);
                MassProperties::new(origin, mass, inertia)
            }
            Self::Cylinder(s) => cylinder_mass(density, s.half_height, s.radius),
            Self::Capsule(s) => {
                let side = cylinder_mass(density, s.half_height, s.radius);
                // The two round ends, a ball parted at its middle
                let ball = Self::Ball(Ball::new(s.radius)).mass_properties(density);
                let (r, h, m) = (s.radius, s.half_height, ball.mass());
                let across = ball.principal_inertia().x + m * (h * h + 0.75 * h * r);
                let ends = Vector::new(across, ball.principal_inertia().y, across);
                MassProperties::new(origin, side.mass() + m, side.principal_inertia() + ends)
            }
            Self::ConvexPolyhedron(s) => {
                let m = compute_hull_mass(&s.hull, density);
                MassProperties::with_inertia(
                    point_of(m.center),
                    m.mass,
                    super::convert::matrix_of(m.inertia),
                )
            }
            Self::TriMesh(_) | Self::HeightField(_) => MassProperties::zero(),
        }
    }

    /// A convex shape as Box3D's queries take one: its corners and the
    /// radius about them. `None` for a hollow one.
    pub(crate) fn proxy(&self) -> Option<ShapeProxy> {
        Some(match self {
            Self::Ball(s) => make_proxy(&[VEC3_ZERO], s.radius),
            Self::Capsule(s) => {
                let end = |y| Vec3 { x: 0.0, y, z: 0.0 };
                make_proxy(&[end(-s.half_height), end(s.half_height)], s.radius)
            }
            Self::Cuboid(s) => {
                let h = s.half_extents;
                let corner = |i: usize| {
                    let side = |bit: usize, v: Real| if i & bit != 0 { v } else { -v };
                    Vec3 {
                        x: side(1, h.x),
                        y: side(2, h.y),
                        z: side(4, h.z),
                    }
                };
                make_proxy(&std::array::from_fn::<Vec3, 8, _>(corner), 0.0)
            }
            Self::Cylinder(s) => make_proxy(&s.corners(), 0.0),
            Self::ConvexPolyhedron(s) => make_proxy(&s.hull.points, 0.0),
            Self::TriMesh(_) | Self::HeightField(_) => return None,
        })
    }

    /// A flat-sided convex shape as Box3D's hull. `None` for a round or a
    /// hollow one.
    pub(crate) fn hull(&self) -> Option<Cow<'_, HullData>> {
        match self {
            Self::Cuboid(s) => {
                let h = s.half_extents.map(|h| h.max(THINNEST));
                Some(Cow::Owned(make_box_hull(h.x, h.y, h.z).base))
            }
            Self::Cylinder(s) => {
                let (h, r) = (s.half_height.max(THINNEST), s.radius.max(THINNEST));
                create_cylinder(2.0 * h, r, -h, CYLINDER_SIDES as i32).map(Cow::Owned)
            }
            Self::ConvexPolyhedron(s) => Some(Cow::Borrowed(&s.hull)),
            _ => None,
        }
    }

    /// [`Self::hull`] moved by `pose`.
    pub(crate) fn placed_hull(&self, pose: &Transform) -> Option<Cow<'_, HullData>> {
        let hull = self.hull()?;
        if *pose == TRANSFORM_IDENTITY {
            return Some(hull);
        }
        clone_and_transform_hull(&hull, *pose, VEC3_ONE).map(Cow::Owned)
    }

    /// Give `visit` every triangle of a hollow shape that `bounds` (in the
    /// shape's frame) may meet, until it breaks.
    pub(crate) fn visit_triangles(
        &self,
        bounds: &Aabb,
        mut visit: impl FnMut([Point<Real>; 3]) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        match self {
            Self::TriMesh(mesh) => {
                let (low, high) = (b_vec(&bounds.mins.coords), b_vec(&bounds.maxs.coords));
                let apart = |a: Vec3, b: Vec3| {
                    a.x > high.x
                        || a.y > high.y
                        || a.z > high.z
                        || b.x < low.x
                        || b.y < low.y
                        || b.z < low.z
                };
                let mut stack = vec![0usize];
                while let Some(at) = stack.pop() {
                    let node = &mesh.data.nodes[at];
                    if apart(node.lower_bound, node.upper_bound) {
                        continue;
                    }
                    if !node.is_leaf() {
                        stack.push(at + node.child_offset() as usize);
                        stack.push(at + 1);
                        continue;
                    }
                    let first = node.triangle_offset as usize;
                    for t in &mesh.data.triangles[first..first + node.triangle_count() as usize] {
                        visit(mesh.corners(t))?;
                    }
                }
            }
            Self::HeightField(field) => {
                let a = &field.data.aabb;
                if bounds.mins.y > a.upper_bound.y || bounds.maxs.y < a.lower_bound.y {
                    return ControlFlow::Continue(());
                }
                let (Some(columns), Some(rows)) = (
                    field.cells(0, bounds.mins.x, bounds.maxs.x),
                    field.cells(1, bounds.mins.z, bounds.maxs.z),
                ) else {
                    return ControlFlow::Continue(());
                };
                for column in columns.0..=columns.1 {
                    for row in rows.0..=rows.1 {
                        field.visit_cell(column, row, bounds.mins.y, bounds.maxs.y, &mut visit)?;
                    }
                }
            }
            _ => {}
        }
        ControlFlow::Continue(())
    }

    /// Give `visit` the triangles of a hollow shape that a box of half size
    /// `extent` may meet on its way from `start` by `delta`, nearest first
    /// as far as their boxes tell, each with how much of `delta` is still
    /// of interest; `visit` answers with what is then. Every length is in
    /// the shape's frame.
    pub(crate) fn visit_swept(
        &self,
        start: &Point<Real>,
        delta: &Vector<Real>,
        extent: &Vector<Real>,
        mut reach: Real,
        mut visit: impl FnMut([Point<Real>; 3], Real) -> Real,
    ) {
        match self {
            Self::TriMesh(mesh) => {
                let inverse = delta.map(|d| 1.0 / d);
                let enters = |low: Vec3, high: Vec3, reach: Real| {
                    let low = point_of(low) - extent;
                    let high = point_of(high) + extent;
                    sweep_enters(start, delta, &inverse, &low, &high, reach)
                };
                let nodes = &mesh.data.nodes;
                let mut stack = Vec::with_capacity(64);
                let Some(t) = enters(nodes[0].lower_bound, nodes[0].upper_bound, reach) else {
                    return;
                };
                stack.push((0usize, t));
                while let Some((at, t)) = stack.pop() {
                    if t > reach {
                        continue;
                    }
                    let node = &nodes[at];
                    if node.is_leaf() {
                        let first = node.triangle_offset as usize;
                        let count = node.triangle_count() as usize;
                        for t in &mesh.data.triangles[first..first + count] {
                            reach = visit(mesh.corners(t), reach);
                        }
                        continue;
                    }
                    let (a, b) = (at + 1, at + node.child_offset() as usize);
                    let ta = enters(nodes[a].lower_bound, nodes[a].upper_bound, reach);
                    let tb = enters(nodes[b].lower_bound, nodes[b].upper_bound, reach);
                    // The nearer last, so it is taken first
                    match (ta, tb) {
                        (Some(ta), Some(tb)) if ta <= tb => stack.extend([(b, tb), (a, ta)]),
                        (Some(ta), Some(tb)) => stack.extend([(a, ta), (b, tb)]),
                        (Some(ta), None) => stack.push((a, ta)),
                        (None, Some(tb)) => stack.push((b, tb)),
                        (None, None) => {}
                    }
                }
            }
            Self::HeightField(field) => {
                let bounds = self.compute_local_aabb();
                let inverse = delta.map(|d| 1.0 / d);
                let (low, high) = (bounds.mins - extent, bounds.maxs + extent);
                let Some(enter) = sweep_enters(start, delta, &inverse, &low, &high, reach) else {
                    return;
                };
                // Cell by cell along the axis it crosses the most of
                let steps = [field.data.scale.z, field.data.scale.x];
                let pace = [delta.x / steps[0], delta.z / steps[1]];
                let (main, axis) = if pace[0].abs() >= pace[1].abs() {
                    (0, 0)
                } else {
                    (1, 2)
                };
                let (across, pace) = (2 - axis, pace[main]);
                let begin = (start[axis] + field.size[main] * 0.5) / steps[main];
                let mut from = enter;
                loop {
                    let at = begin + pace * from;
                    let border = if pace > 0.0 {
                        at.floor() + 1.0
                    } else {
                        at.ceil() - 1.0
                    };
                    // (Nothing crossed: the whole way is over one cell)
                    let to = if pace == 0.0 {
                        reach
                    } else {
                        ((border - begin) / pace).max(from + 1.0e-3 / pace.abs())
                    };
                    let end = to.min(reach);
                    let (a, b) = (start + delta * from, start + delta * end);
                    let span = |i: usize| (a[i].min(b[i]) - extent[i], a[i].max(b[i]) + extent[i]);
                    let (m, c, y) = (span(axis), span(across), span(1));
                    if let (Some(mains), Some(crosses)) =
                        (field.cells(main, m.0, m.1), field.cells(1 - main, c.0, c.1))
                    {
                        for i in mains.0..=mains.1 {
                            for j in crosses.0..=crosses.1 {
                                let (column, row) = if main == 0 { (i, j) } else { (j, i) };
                                let _ = field.visit_cell(column, row, y.0, y.1, |t| {
                                    reach = visit(t, reach);
                                    ControlFlow::Continue(())
                                });
                            }
                        }
                    }
                    if to >= reach {
                        break;
                    }
                    from = to;
                }
            }
            _ => {}
        }
    }
}

impl TriMesh {
    fn corners(&self, t: &box3d_rust::mesh::MeshTriangle) -> [Point<Real>; 3] {
        [t.index1, t.index2, t.index3].map(|i| point_of(self.data.vertices[i as usize]))
    }
}

impl HeightField {
    /// A cell's triangles, if any of it lies between two heights.
    fn visit_cell(
        &self,
        column: usize,
        row: usize,
        low: Real,
        high: Real,
        mut visit: impl FnMut([Point<Real>; 3]) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        let [first, second] = self.triangles_at(column, row);
        let heights = [first[0].y, first[1].y, first[2].y, second[1].y];
        if heights.iter().all(|h| *h > high) || heights.iter().all(|h| *h < low) {
            return ControlFlow::Continue(());
        }
        visit(first)?;
        visit(second)
    }
}

/// How much of `delta` a point has covered when it enters a box, if it does
/// within `reach`.
pub(crate) fn sweep_enters(
    start: &Point<Real>,
    delta: &Vector<Real>,
    inverse: &Vector<Real>,
    low: &Point<Real>,
    high: &Point<Real>,
    reach: Real,
) -> Option<Real> {
    let (mut near, mut far) = (0.0 as Real, reach);
    for i in 0..3 {
        if delta[i] == 0.0 {
            if start[i] < low[i] || start[i] > high[i] {
                return None;
            }
            continue;
        }
        let a = (low[i] - start[i]) * inverse[i];
        let b = (high[i] - start[i]) * inverse[i];
        near = near.max(a.min(b));
        far = far.min(a.max(b));
        if near > far {
            return None;
        }
    }
    Some(near)
}

fn cylinder_mass(density: Real, half_height: Real, radius: Real) -> MassProperties {
    let r2 = radius * radius;
    let mass = density * std::f32::consts::PI * r2 * 2.0 * half_height;
    let across = mass * (r2 * 0.25 + half_height * half_height / 3.0);
    MassProperties::new(
        Point::origin(),
        mass,
        Vector::new(across, mass * r2 * 0.5, across),
    )
}

/// A shape held in common by every collider of it.
#[derive(Clone, Debug)]
pub struct SharedShape(Arc<Shape>);

impl SharedShape {
    pub fn new(shape: impl Into<Shape>) -> Self {
        Self(Arc::new(shape.into()))
    }

    pub fn ball(radius: Real) -> Self {
        Self::new(Ball::new(radius))
    }

    pub fn cuboid(hx: Real, hy: Real, hz: Real) -> Self {
        Self::new(Cuboid::new(Vector::new(hx, hy, hz)))
    }

    pub fn capsule_y(half_height: Real, radius: Real) -> Self {
        Self::new(Capsule::new_y(half_height, radius))
    }

    pub fn cylinder(half_height: Real, radius: Real) -> Self {
        Self::new(Cylinder::new(half_height, radius))
    }

    /// See [`ConvexPolyhedron::from_points`].
    pub fn convex_hull(points: &[Point<Real>]) -> Option<Self> {
        ConvexPolyhedron::from_points(points)
            .map(|s| Self::new(Shape::ConvexPolyhedron(Box::new(s))))
    }

    /// See [`TriMesh::one_sided`].
    pub fn solid_surface(points: &[Point<Real>], triangles: &[[u32; 3]]) -> Option<Self> {
        TriMesh::one_sided(points, triangles).map(|s| Self::new(Shape::TriMesh(s)))
    }

    /// See [`TriMesh::two_sided`].
    pub fn sheet(points: &[Point<Real>], triangles: &[[u32; 3]]) -> Option<Self> {
        TriMesh::two_sided(points, triangles).map(|s| Self::new(Shape::TriMesh(s)))
    }

    /// Whether two colliders hold the one shape.
    pub fn same_as(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Deref for SharedShape {
    type Target = Shape;

    fn deref(&self) -> &Shape {
        &self.0
    }
}

impl AsRef<Shape> for SharedShape {
    fn as_ref(&self) -> &Shape {
        &self.0
    }
}
