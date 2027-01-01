//! One shape against another, or against a ray: Box3D's distances and
//! manifolds, with what Flint's queries ask besides. A ray can start inside
//! a shape and find its way out, a surface is hit from either side, and a
//! sweep stops at a distance of the caller's choosing.

use super::convert::{b_point, b_pose, b_vec, point_of, vec_of};
use super::math::{Isometry, Point, Real, Vector};
use super::query::{Aabb, Contact, Ray, RayIntersection, ShapeCastHit, ShapeCastOptions};
use super::shape::Shape;
use box3d_rust::distance::{
    make_proxy, shape_distance, DistanceInput, DistanceOutput, ShapeProxy, SimplexCache,
};
use box3d_rust::geometry::{Capsule as BCapsule, Sphere};
use box3d_rust::hull::{clone_and_transform_hull, HullData};
use box3d_rust::manifold::{
    collide_capsule_and_sphere, collide_capsules, collide_hull_and_capsule,
    collide_hull_and_sphere, collide_hulls, collide_triangle_and_capsule,
    collide_triangle_and_hull, collide_triangle_and_sphere, LocalManifold, LocalManifoldPoint,
    SatCache,
};
use box3d_rust::math_functions::{transform_point, Transform, Vec3, VEC3_ONE, VEC3_ZERO};
use std::borrow::Cow;
use std::ops::ControlFlow;

/// Closer than this two shapes touch: what single precision makes of a
/// metre a few times over.
const TOUCHING: Real = 1.0e-4;
/// Cores closer than this are in each other, and the distance between them
/// says nothing of the way out.
const INSIDE: Real = 1.0e-6;
/// A sweep closes on a shape in two or three advances, a grazing one in a
/// few more.
const ADVANCES: usize = 32;
/// Points a single manifold may hold: the most one of Box3D's clips makes.
const MANIFOLD_POINTS: usize = 64;

// ----------------------------------------------------------------------
// Rays
// ----------------------------------------------------------------------

/// Where a line is inside a convex shape: in at the first, out at the
/// second, each with the shape's outward normal there.
type Crossing = ((Real, Vector<Real>), (Real, Vector<Real>));

const EVERYWHERE: (Real, Real) = (Real::NEG_INFINITY, Real::INFINITY);

/// The part of a line behind some planes.
fn behind_planes(
    planes: impl Iterator<Item = (Vector<Real>, Real)>,
    origin: &Vector<Real>,
    dir: &Vector<Real>,
) -> Option<Crossing> {
    let none = Vector::zeros();
    let (mut enter, mut leave) = ((EVERYWHERE.0, none), (EVERYWHERE.1, none));
    for (normal, offset) in planes {
        let above = normal.dot(origin) - offset;
        let rate = normal.dot(dir);
        if rate == 0.0 {
            if above > 0.0 {
                return None;
            }
            continue;
        }
        let t = -above / rate;
        if rate < 0.0 && t > enter.0 {
            enter = (t, normal);
        } else if rate > 0.0 && t < leave.0 {
            leave = (t, normal);
        }
    }
    (enter.0 <= leave.0).then_some((enter, leave))
}

fn through_ball(
    centre: Vector<Real>,
    radius: Real,
    origin: &Vector<Real>,
    dir: &Vector<Real>,
) -> Option<Crossing> {
    let from = origin - centre;
    let a = dir.norm_squared();
    let b = from.dot(dir);
    // Measured at the line's nearest point, which keeps its precision for a
    // ray from far away
    let nearest = from - dir * (b / a);
    let d = radius * radius - nearest.norm_squared();
    if d < 0.0 {
        return None;
    }
    let (middle, half) = (-b / a, (d / a).sqrt());
    let at = |t: Real| {
        let n = from + dir * t;
        (t, n.try_normalize(1.0e-12).unwrap_or_else(Vector::y))
    };
    Some((at(middle - half), at(middle + half)))
}

/// Through the round side of an endless upright cylinder.
fn through_side(radius: Real, origin: &Vector<Real>, dir: &Vector<Real>) -> Option<Crossing> {
    let flat = Vector::new(dir.x, 0.0, dir.z);
    let from = Vector::new(origin.x, 0.0, origin.z);
    if flat.norm_squared() <= 1.0e-14 * dir.norm_squared() {
        let none = Vector::zeros();
        return (from.norm_squared() <= radius * radius)
            .then_some(((EVERYWHERE.0, none), (EVERYWHERE.1, none)));
    }
    through_ball(Vector::zeros(), radius, &from, &flat)
}

fn both(a: Option<Crossing>, b: Option<Crossing>) -> Option<Crossing> {
    let (a, b) = (a?, b?);
    let enter = if a.0 .0 >= b.0 .0 { a.0 } else { b.0 };
    let leave = if a.1 .0 <= b.1 .0 { a.1 } else { b.1 };
    (enter.0 <= leave.0).then_some((enter, leave))
}

/// Of two parts of one convex whole.
fn either(a: Option<Crossing>, b: Option<Crossing>) -> Option<Crossing> {
    match (a, b) {
        (Some(a), Some(b)) => Some((
            if a.0 .0 <= b.0 .0 { a.0 } else { b.0 },
            if a.1 .0 >= b.1 .0 { a.1 } else { b.1 },
        )),
        (a, b) => a.or(b),
    }
}

fn slab(half: Real, axis: usize) -> [(Vector<Real>, Real); 2] {
    let mut up = Vector::zeros();
    up[axis] = 1.0;
    [(up, half), (-up, half)]
}

fn crossing(shape: &Shape, origin: &Vector<Real>, dir: &Vector<Real>) -> Option<Crossing> {
    match shape {
        Shape::Ball(s) => through_ball(Vector::zeros(), s.radius, origin, dir),
        Shape::Cuboid(s) => {
            let sides = (0..3).flat_map(|i| slab(s.half_extents[i], i));
            behind_planes(sides, origin, dir)
        }
        Shape::Cylinder(s) => both(
            through_side(s.radius, origin, dir),
            behind_planes(slab(s.half_height, 1).into_iter(), origin, dir),
        ),
        Shape::Capsule(s) => {
            let (h, r) = (s.half_height(), s.radius);
            let side = both(
                through_side(r, origin, dir),
                behind_planes(slab(h, 1).into_iter(), origin, dir),
            );
            let ends = either(
                through_ball(Vector::y() * h, r, origin, dir),
                through_ball(Vector::y() * -h, r, origin, dir),
            );
            either(side, ends)
        }
        Shape::ConvexPolyhedron(s) => behind_planes(s.planes(), origin, dir),
        Shape::TriMesh(_) | Shape::HeightField(_) => None,
    }
}

/// How far along a ray a triangle is, whichever side it comes from.
fn ray_on_triangle(
    origin: &Point<Real>,
    dir: &Vector<Real>,
    [a, b, c]: &[Point<Real>; 3],
) -> Option<(Real, Vector<Real>)> {
    let (ab, ac) = (b - a, c - a);
    let normal = ab.cross(&ac);
    let rate = normal.dot(dir);
    if rate == 0.0 {
        return None;
    }
    let t = normal.dot(&(a - origin)) / rate;
    if t < 0.0 {
        return None;
    }
    // Each edge seen from the ray: on one side of all three, and it goes
    // through. Two triangles that share an edge measure it alike, so none
    // slips between them
    let (pa, pb, pc) = (a - origin, b - origin, c - origin);
    let side = |p: &Vector<Real>, q: &Vector<Real>| dir.dot(&p.cross(q)) * rate.signum();
    if side(&pa, &pb) < 0.0 || side(&pb, &pc) < 0.0 || side(&pc, &pa) < 0.0 {
        return None;
    }
    let facing = if rate > 0.0 { -normal } else { normal };
    Some((t, facing.try_normalize(0.0)?))
}

/// What `ray` meets of `shape` at `pose` within `max` times its direction.
/// From inside a solid one: at once, with no normal, when `solid`, else
/// where it comes out. A surface is hit from either side, its normal on the
/// ray's.
pub(crate) fn cast_ray(
    shape: &Shape,
    pose: &Isometry<Real>,
    ray: &Ray,
    max: Real,
    solid: bool,
) -> Option<RayIntersection> {
    let origin = pose.inverse_transform_point(&ray.origin);
    let dir = pose.inverse_transform_vector(&ray.dir);
    if dir == Vector::zeros() {
        return None;
    }
    let (distance, normal) = if shape.is_convex() {
        let ((enter, facing), (leave, away)) = crossing(shape, &origin.coords, &dir)?;
        if leave < 0.0 || enter > max {
            return None;
        } else if enter >= 0.0 {
            (enter, facing)
        } else if solid {
            (0.0, Vector::zeros())
        } else if leave <= max {
            (leave, -away)
        } else {
            return None;
        }
    } else {
        let mut best: Option<(Real, Vector<Real>)> = None;
        let none = Vector::zeros();
        shape.visit_swept(
            &origin,
            &dir,
            &none,
            max,
            |triangle, reach| match ray_on_triangle(&origin, &dir, &triangle) {
                Some(hit) if hit.0 <= reach => {
                    best = Some(hit);
                    hit.0
                }
                _ => reach,
            },
        );
        best?
    };
    Some(RayIntersection {
        time_of_impact: distance,
        normal: pose.rotation * normal,
    })
}

// ----------------------------------------------------------------------
// Distances
// ----------------------------------------------------------------------

fn apart(a: &ShapeProxy, b: &ShapeProxy, b_in_a: Transform) -> DistanceOutput {
    shape_distance(
        &DistanceInput {
            proxy_a: *a,
            proxy_b: *b,
            transform: b_in_a,
            use_radii: false,
        },
        &mut SimplexCache::default(),
        None,
    )
}

/// A triangle as a proxy about its first corner, and that corner.
fn triangle_proxy([a, b, c]: &[Point<Real>; 3]) -> (ShapeProxy, Vector<Real>) {
    let proxy = make_proxy(&[VEC3_ZERO, b_vec(&(b - a)), b_vec(&(c - a))], 0.0);
    (proxy, a.coords)
}

fn moved(t: Transform, by: &Vector<Real>) -> Transform {
    let p = vec_of(t.p) + by;
    Transform {
        p: b_vec(&p),
        q: t.q,
    }
}

/// Whether two shapes meet. Of two hollow ones, never.
pub(crate) fn overlap(a: &Shape, at_a: &Isometry<Real>, b: &Shape, at_b: &Isometry<Real>) -> bool {
    let Some(proxy_b) = b.proxy() else {
        return a.is_convex() && overlap(b, at_b, a, at_a);
    };
    let b_in_a = at_a.inv_mul(at_b);
    let meet = |proxy_a: &ShapeProxy, t: Transform| {
        apart(proxy_a, &proxy_b, t).distance <= proxy_a.radius + proxy_b.radius + INSIDE
    };
    if let Some(proxy_a) = a.proxy() {
        return meet(&proxy_a, b_pose(&b_in_a));
    }
    a.visit_triangles(&b.compute_aabb(&b_in_a), |triangle| {
        let (proxy_a, corner) = triangle_proxy(&triangle);
        if meet(&proxy_a, moved(b_pose(&b_in_a), &-corner)) {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        }
    })
    .is_break()
}

/// How far `b` goes along `delta` before it is `target` from `a`, and the
/// nearest points then. In `a`'s frame. At nothing when it begins that near.
fn advance(
    a: &ShapeProxy,
    b: &ShapeProxy,
    b_in_a: Transform,
    delta: &Vector<Real>,
    target: Real,
    reach: Real,
) -> Option<(Real, DistanceOutput)> {
    let radii = a.radius + b.radius;
    let mut input = DistanceInput {
        proxy_a: *a,
        proxy_b: *b,
        transform: b_in_a,
        use_radii: false,
    };
    let mut cache = SimplexCache::default();
    let mut gone = 0.0;
    let mut last = None;
    for _ in 0..ADVANCES {
        let out = shape_distance(&input, &mut cache, None);
        if out.distance <= INSIDE {
            // In each other from the start, or a rounding too far on
            return Some((gone, last.unwrap_or(out)));
        }
        let gap = out.distance - radii - target;
        if gap <= TOUCHING {
            return Some((gone, out));
        }
        let closing = -delta.dot(&vec_of(out.normal));
        if closing <= 0.0 {
            return None;
        }
        gone += gap / closing;
        if gone > reach {
            return None;
        }
        last = Some(out);
        input.transform = moved(b_in_a, &(delta * gone));
    }
    // Still closing in: as near as it came, and no nearer
    last.map(|out| (gone, out))
}

/// Move `b` from `at_b` by `delta` and say how much of it goes before it is
/// `options.target_distance` from `a`.
pub(crate) fn cast_shape(
    a: &Shape,
    at_a: &Isometry<Real>,
    b: &Shape,
    at_b: &Isometry<Real>,
    delta: &Vector<Real>,
    options: &ShapeCastOptions,
) -> Option<ShapeCastHit> {
    let proxy_b = b.proxy()?;
    let b_in_a = at_a.inv_mul(at_b);
    let local = at_a.inverse_transform_vector(delta);
    let target = options.target_distance;
    let start = b_pose(&b_in_a);
    // Box3D's loops over nothing but directions never end a still sweep
    let found = |piece: Piece, proxy_a: &ShapeProxy, corner: Vector<Real>, reach: Real| {
        let t = moved(start, &-corner);
        let (gone, out) = advance(proxy_a, &proxy_b, t, &local, target, reach)?;
        let (normal, point) = if gone > 0.0 {
            let n = vec_of(out.normal);
            (n, point_of(out.point_a) + n * proxy_a.radius + corner)
        } else {
            // Already there: the way out, and nothing in the way of leaving
            // by it unless asked to stop at any touch
            let c = meeting(piece, b, &b_in_a, target + TOUCHING)?;
            if !options.stop_at_penetration && c.normal1.dot(&local) >= 0.0 {
                return None;
            }
            (c.normal1, c.point1)
        };
        Some(ShapeCastHit {
            time_of_impact: gone,
            witness1: at_a * point,
            normal1: at_a.rotation * normal,
            penetrating: gone == 0.0,
        })
    };
    if let Some(proxy_a) = a.proxy() {
        let whole = Piece::Shape(a);
        return found(whole, &proxy_a, Vector::zeros(), options.max_time_of_impact);
    }
    let bounds = b.compute_aabb(&b_in_a).loosened(target + TOUCHING);
    let mut best = None;
    shape_sweep(
        a,
        &bounds,
        &local,
        options.max_time_of_impact,
        |triangle, reach| {
            let (proxy_a, corner) = triangle_proxy(&triangle);
            match found(Piece::Triangle(&triangle), &proxy_a, corner, reach) {
                Some(hit) => {
                    best = Some(hit);
                    hit.time_of_impact
                }
                None => reach,
            }
        },
    );
    best
}

fn shape_sweep(
    a: &Shape,
    bounds: &Aabb,
    delta: &Vector<Real>,
    reach: Real,
    visit: impl FnMut([Point<Real>; 3], Real) -> Real,
) {
    a.visit_swept(
        &bounds.center(),
        delta,
        &bounds.half_extents(),
        reach,
        visit,
    );
}

// ----------------------------------------------------------------------
// Contacts
// ----------------------------------------------------------------------

/// A convex part of a shape: all of it, or one of a surface's triangles.
#[derive(Clone, Copy)]
enum Piece<'a> {
    Shape(&'a Shape),
    Triangle(&'a [Point<Real>; 3]),
}

/// The nearest points of a piece of `a` and `b`, when they are within
/// `within` of each other: in `a`'s frame, normals and points alike.
fn meeting(piece: Piece, b: &Shape, b_in_a: &Isometry<Real>, within: Real) -> Option<Contact> {
    let proxy_b = b.proxy()?;
    let (proxy_a, corner) = match piece {
        Piece::Shape(a) => (a.proxy()?, Vector::zeros()),
        Piece::Triangle(t) => triangle_proxy(t),
    };
    let out = apart(&proxy_a, &proxy_b, moved(b_pose(b_in_a), &-corner));
    if out.distance > INSIDE {
        let dist = out.distance - proxy_a.radius - proxy_b.radius;
        if dist > within {
            return None;
        }
        let normal = vec_of(out.normal);
        return Some(Contact {
            point1: point_of(out.point_a) + normal * proxy_a.radius + corner,
            point2: point_of(out.point_b) - normal * proxy_b.radius + corner,
            normal1: normal,
            normal2: -normal,
            dist,
        });
    }
    deepest(piece, b, b_in_a)
}

/// Two convex pieces whose cores are in each other: the shortest way apart,
/// as Box3D's own contacts have it.
fn deepest(piece: Piece, b: &Shape, b_in_a: &Isometry<Real>) -> Option<Contact> {
    let mut points = [LocalManifoldPoint::default(); MANIFOLD_POINTS];
    let mut m = LocalManifold::new(&mut points);
    let room = MANIFOLD_POINTS as i32;
    let t = b_pose(b_in_a);
    let mut flipped = false;
    match (piece, Core::of(b)?) {
        (Piece::Triangle(triangle), core) => {
            // Box3D's triangles are met from their front: this one's is the
            // side `b` is on
            let [p, q, r] = triangle;
            let facing = (q - p).cross(&(r - p));
            let middle = b_in_a * b.compute_local_aabb().center();
            let front = facing.dot(&(middle - p)) >= 0.0;
            let corners = if front { [p, q, r] } else { [p, r, q] }.map(b_point);
            match core {
                Core::Ball(mut s) => {
                    s.center = transform_point(t, s.center);
                    collide_triangle_and_sphere(&mut m, room, &corners, &s);
                }
                Core::Capsule(mut s) => {
                    s.center1 = transform_point(t, s.center1);
                    s.center2 = transform_point(t, s.center2);
                    let cache = &mut SimplexCache::default();
                    collide_triangle_and_capsule(&mut m, room, &corners, &s, cache);
                }
                Core::Hull(hull) => {
                    let hull = clone_and_transform_hull(&hull, t, VEC3_ONE)?;
                    let [p, q, r] = corners;
                    let cache = &mut SatCache::default();
                    collide_triangle_and_hull(&mut m, room, p, q, r, &hull, cache, true);
                }
            }
        }
        (Piece::Shape(a), core_b) => {
            let back = b_pose(&b_in_a.inverse());
            let cache = &mut SimplexCache::default();
            match (Core::of(a)?, core_b) {
                (Core::Hull(a), Core::Hull(b)) => {
                    collide_hulls(&mut m, room, &a, &b, t, &mut SatCache::default());
                }
                (Core::Hull(a), Core::Capsule(b)) => {
                    collide_hull_and_capsule(&mut m, room, &a, &b, t, cache);
                }
                (Core::Hull(a), Core::Ball(b)) => {
                    collide_hull_and_sphere(&mut m, room, &a, &b, t, cache);
                }
                (Core::Capsule(a), Core::Hull(b)) => {
                    flipped = true;
                    collide_hull_and_capsule(&mut m, room, &b, &a, back, cache);
                }
                (Core::Ball(a), Core::Hull(b)) => {
                    flipped = true;
                    collide_hull_and_sphere(&mut m, room, &b, &a, back, cache);
                }
                (Core::Capsule(a), Core::Capsule(b)) => {
                    collide_capsules(&mut m, room, &a, &b, t);
                }
                (Core::Capsule(a), Core::Ball(b)) => {
                    collide_capsule_and_sphere(&mut m, room, &a, &b, t);
                }
                (Core::Ball(a), Core::Capsule(b)) => {
                    flipped = true;
                    collide_capsule_and_sphere(&mut m, room, &b, &a, back);
                }
                // One centre on the other: no way is shorter than another
                (Core::Ball(_), Core::Ball(_)) => {}
            }
        }
    }
    let (normal, count) = (vec_of(m.normal), m.point_count as usize);
    let deepest = points[..count]
        .iter()
        .min_by(|a, b| a.separation.total_cmp(&b.separation));
    let (mut normal, mut point, dist) = match deepest {
        Some(p) => (normal, point_of(p.point), p.separation),
        // Nothing to choose by: up, as far as the two are deep
        None => {
            let at = Point::from(b_in_a.translation.vector);
            let deep = |s: &Shape| s.compute_local_aabb().half_extents().min();
            let a_deep = match piece {
                Piece::Shape(a) => deep(a),
                Piece::Triangle(_) => 0.0,
            };
            (Vector::y(), at, -(a_deep + deep(b)))
        }
    };
    if flipped && deepest.is_some() {
        normal = -(b_in_a.rotation * normal);
        point = b_in_a * point;
    }
    Some(Contact {
        point1: point - normal * (dist * 0.5),
        point2: point + normal * (dist * 0.5),
        normal1: normal,
        normal2: -normal,
        dist,
    })
}

/// A convex shape as Box3D's manifolds take it, for as long as a question.
#[allow(clippy::large_enum_variant)]
enum Core<'a> {
    Ball(Sphere),
    Capsule(BCapsule),
    Hull(Cow<'a, HullData>),
}

impl<'a> Core<'a> {
    fn of(shape: &'a Shape) -> Option<Self> {
        Some(match shape {
            Shape::Ball(s) => Self::Ball(Sphere {
                center: VEC3_ZERO,
                radius: s.radius,
            }),
            Shape::Capsule(s) => {
                let end = |y| Vec3 { x: 0.0, y, z: 0.0 };
                Self::Capsule(BCapsule {
                    center1: end(-s.half_height()),
                    center2: end(s.half_height()),
                    radius: s.radius,
                })
            }
            _ => Self::Hull(shape.hull()?),
        })
    }
}

/// Give `visit` where each convex part of `a` (all of it, or a surface's
/// triangles) and `b` are within `within` of each other, in world space.
/// `b` is convex, or `a` is and the two are asked the other way round.
pub(crate) fn contacts(
    a: &Shape,
    at_a: &Isometry<Real>,
    b: &Shape,
    at_b: &Isometry<Real>,
    within: Real,
    visit: &mut dyn FnMut(Contact),
) {
    if !b.is_convex() {
        if a.is_convex() {
            contacts(b, at_b, a, at_a, within, &mut |c| visit(c.flipped()));
        }
        return;
    }
    let b_in_a = at_a.inv_mul(at_b);
    if a.is_convex() {
        if let Some(c) = meeting(Piece::Shape(a), b, &b_in_a, within) {
            visit(c.placed(at_a));
        }
        return;
    }
    let bounds = b.compute_aabb(&b_in_a).loosened(within.max(0.0));
    let _ = a.visit_triangles(&bounds, |triangle| {
        if let Some(c) = meeting(Piece::Triangle(&triangle), b, &b_in_a, within) {
            visit(c.placed(at_a));
        }
        ControlFlow::Continue(())
    });
}
