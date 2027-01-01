//! Each eye's camera, and the middle of it drawn sharper than its edge.

use super::state::{forward, Fov, Lens, Pose};
use flint_core::Vec3;
use flint_physics::engine::prelude::*;
use flint_render::Camera;

fn vec3(v: Vector<Real>) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

/// Put a camera at a pose, looking its way.
pub fn place(camera: &mut Camera, pose: &Pose) {
    let (at, f) = (pose.translation.vector, forward(pose));
    camera.mode = flint_render::CameraMode::FirstPerson;
    camera.orthographic = false;
    camera.position = vec3(at);
    camera.target = vec3(at + f);
    camera.up = vec3(pose.rotation * vector![0.0, 1.0, 0.0]);
    // The engine's yaw looks down +Z at 0
    camera.yaw = f.x.atan2(f.z);
    camera.pitch = f.y.clamp(-1.0, 1.0).asin();
}

/// What a lens sees, as the engine's camera: an eye sees further out than
/// in, which its projection's middle moved off the picture's says.
pub fn camera_of(base: &Camera, pose: &Pose, fov: &Fov, near: f32) -> Camera {
    let mut camera = base.clone();
    place(&mut camera, pose);
    let (w, h) = (fov.right - fov.left, fov.up - fov.down);
    camera.fov = 2.0 * (h / 2.0).atan().to_degrees();
    camera.aspect = w / h;
    camera.ndc_offset = [-(fov.right + fov.left) / w, -(fov.up + fov.down) / h];
    camera.near = camera.near.min(near);
    camera
}

/// One camera that sees all both eyes do, from a little behind them: what
/// the shadows both share are fitted to. `lenses` are beside `head`.
pub fn camera_of_both(base: &Camera, head: &Pose, lenses: &[Lens; 2], near: f32) -> Camera {
    // The corners of what each eye sees, in the head's own frame: a headset
    // may have its screens turned outward
    let mut all: Option<Fov> = None;
    for lens in lenses {
        for x in [lens.fov.left, lens.fov.right] {
            for y in [lens.fov.up, lens.fov.down] {
                let d = lens.pose.rotation * vector![x, y, -1.0];
                let z = (-d.z).max(0.05);
                let corner = Fov {
                    left: d.x / z,
                    right: d.x / z,
                    up: d.y / z,
                    down: d.y / z,
                };
                all = Some(all.map_or(corner, |a| a.both(&corner)));
            }
        }
    }
    let fov = all.unwrap_or_else(|| Fov::even(95.0));
    let out = |lens: &Lens| lens.pose.translation.x.abs() / fov.right.min(-fov.left).max(0.1);
    let back = out(&lenses[0]).max(out(&lenses[1]));
    let pose = head * Pose::translation(0.0, 0.0, back);
    camera_of(base, &pose, &fov, near)
}

/// The sharp middle of an eye's picture: about where it looks straight
/// ahead, which is not the picture's own middle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Middle {
    /// Its corner and its size in the eye's pixels
    pub at: (u32, u32),
    pub size: (u32, u32),
    pub fov: Fov,
}

/// The middle `share` of an eye of `size` pixels that sees `fov`, on whole
/// pixels so it is laid over the rest without being sampled again.
pub fn middle(fov: &Fov, size: (u32, u32), share: f32) -> Middle {
    let (w, h) = (fov.right - fov.left, fov.up - fov.down);
    // A multiple of eight, so the targets made for it suit every pass
    let side = |s: u32| (((s as f32 * share / 8.0).round() as u32) * 8).clamp(8, s);
    let part = (side(size.0), side(size.1));
    let corner = |ahead: f32, part: u32, whole: u32| {
        let at = ahead * whole as f32 - part as f32 / 2.0;
        (at.round().max(0.0) as u32).min(whole - part)
    };
    let at = (
        corner(-fov.left / w, part.0, size.0),
        corner(fov.up / h, part.1, size.1),
    );
    let x = |px: u32| fov.left + w * px as f32 / size.0 as f32;
    let y = |px: u32| fov.up - h * px as f32 / size.1 as f32;
    Middle {
        at,
        size: part,
        fov: Fov {
            left: x(at.0),
            right: x(at.0 + part.0),
            up: y(at.1),
            down: y(at.1 + part.1),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LEFT: Fov = Fov {
        left: -1.4,
        right: 0.9,
        up: 1.2,
        down: -1.3,
    };

    /// Where a point of an eye's own frame lands on its picture, -1 to 1.
    fn seen(camera: &Camera, p: Vector<Real>) -> [f32; 2] {
        let m = camera.view_projection_matrix();
        let v = [p.x, p.y, p.z, 1.0];
        let row = |r: usize| (0..4).map(|c| m[c][r] * v[c]).sum::<f32>();
        [row(0) / row(3), row(1) / row(3)]
    }

    #[test]
    fn an_eye_sees_to_the_tangents_its_lens_says() {
        let pose = Pose::from_parts(
            Translation::new(1.0, 2.0, 3.0),
            Rotation::from_euler_angles(0.3, 1.1, -0.4),
        );
        let camera = camera_of(&Camera::new(), &pose, &LEFT, 0.05);
        for (x, y, at) in [
            (LEFT.left, LEFT.up, [-1.0, 1.0]),
            (LEFT.right, LEFT.up, [1.0, 1.0]),
            (LEFT.left, LEFT.down, [-1.0, -1.0]),
            (LEFT.right, LEFT.down, [1.0, -1.0]),
        ] {
            let p = pose * Point::new(x * 7.0, y * 7.0, -7.0);
            let got = seen(&camera, p.coords);
            assert!(
                (got[0] - at[0]).abs() < 1e-3 && (got[1] - at[1]).abs() < 1e-3,
                "{got:?} for {at:?}"
            );
        }
    }

    #[test]
    fn the_shadows_camera_sees_all_that_either_eye_does() {
        let right = Fov {
            left: -LEFT.right,
            right: -LEFT.left,
            ..LEFT
        };
        let lens = |x: f32, out: f32, fov| Lens {
            pose: Pose::new(vector![x, 0.0, 0.0], vector![0.0, out, 0.0]),
            fov,
        };
        // Screens turned five degrees outward, as an Index's
        let lenses = [lens(-0.034, 0.087, LEFT), lens(0.034, -0.087, right)];
        let head = Pose::new(vector![0.0, 1.6, 0.0], vector![0.2, 0.7, 0.1]);
        let both = camera_of_both(&Camera::new(), &head, &lenses, 0.05);
        for lens in &lenses {
            for depth in [0.1, 1.0, 50.0] {
                for (x, y) in [
                    (lens.fov.left, lens.fov.up),
                    (lens.fov.right, lens.fov.down),
                    (lens.fov.left, lens.fov.down),
                    (lens.fov.right, lens.fov.up),
                ] {
                    let p = head * lens.pose * Point::new(x * depth, y * depth, -depth);
                    let got = seen(&both, p.coords);
                    assert!(got.iter().all(|c| c.abs() < 1.03), "{got:?} at {depth}");
                }
            }
        }
    }

    #[test]
    fn the_sharp_middle_is_where_the_eye_looks() {
        let m = middle(&LEFT, (2000, 2000), 0.5);
        assert_eq!(m.size, (1000, 1000));
        // Straight ahead is its own middle, and right of the whole's
        assert!((m.fov.left + m.fov.right).abs() < 0.01, "{m:?}");
        assert!((m.fov.up + m.fov.down).abs() < 0.01, "{m:?}");
        assert!(m.at.0 > 500);
        // One that would stick out is held inside
        let edge = middle(&LEFT, (1000, 1000), 0.9);
        assert!(edge.at.0 + edge.size.0 <= 1000 && edge.at.1 + edge.size.1 <= 1000);
    }
}
