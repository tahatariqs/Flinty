//! The player's body: what walks, turns, teleports, climbs and falls under
//! the head. It is a capsule as tall as the head is high, swept through the
//! world each step; it has no body of its own in physics unless the rig's
//! entity has one (kinematic), which then follows it.
//!
//! The play space is laid under it. A step the player takes in the room is
//! the body's too, and where the world stops the body the play space stops
//! with it: a wall is never walked through, it comes along.

use super::state::{standing, yaw_of, yaw_turn, Pose, VrState};
use crate::VR_RIG;
use flint_core::EntityId;
use flint_ecs::FlintWorld;
use flint_physics::engine::control::{
    CharacterAutostep, CharacterLength, KinematicCharacterController,
};
use flint_physics::engine::prelude::*;
use flint_physics::PhysicsSystem;

/// How a stick moves the player.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Move {
    Smooth,
    Teleport,
    Both,
    None,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Turn {
    Snap,
    Smooth,
    None,
}

/// Which bodies a hand closes on, and which walls it holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Takes {
    /// Those with the component for it
    Marked,
    /// Every dynamic body, or everything that stands still
    Any,
    None,
}

/// The rig's `vr_rig`, as it is this step.
#[derive(Debug, Clone, Copy)]
pub struct Tuning {
    pub enabled: bool,
    pub moves: Move,
    /// The stick moves the way the head looks, or the hand points
    pub by_hand: bool,
    /// The left stick turns and the right moves
    pub left_handed: bool,
    pub speed: f32,
    pub turn: Turn,
    pub snap: f32,
    pub turn_speed: f32,
    pub radius: f32,
    pub step: f32,
    pub slope: f32,
    pub gravity: f32,
    pub reach: f32,
    pub grabs: Takes,
    pub climbs: Takes,
    pub grab_by_trigger: bool,
    pub launch: f32,
}

impl Tuning {
    pub fn read(world: &FlintWorld, rig: EntityId) -> Self {
        let v = world.view(rig, VR_RIG);
        let takes = |field: &str, default: &'static str, any: &'static str| match v.choice(
            field,
            &["marked", any, "none"],
            default,
        ) {
            "marked" => Takes::Marked,
            "none" => Takes::None,
            _ => Takes::Any,
        };
        Self {
            enabled: v.bool("enabled", true),
            moves: match v.choice("move", &["smooth", "teleport", "both", "none"], "both") {
                "smooth" => Move::Smooth,
                "teleport" => Move::Teleport,
                "none" => Move::None,
                _ => Move::Both,
            },
            by_hand: v.choice("direction", &["head", "hand"], "head") == "hand",
            left_handed: v.choice("move_hand", &["left", "right"], "left") == "right",
            speed: v.f32("speed", 2.0).max(0.0),
            turn: match v.choice("turn", &["snap", "smooth", "none"], "snap") {
                "smooth" => Turn::Smooth,
                "none" => Turn::None,
                _ => Turn::Snap,
            },
            snap: v.f32("snap_degrees", 30.0).clamp(1.0, 180.0).to_radians(),
            turn_speed: v.f32("turn_speed", 120.0).max(0.0).to_radians(),
            radius: v.f32("radius", 0.2).clamp(0.05, 1.0),
            step: v.f32("step_height", 0.35).clamp(0.0, 1.0),
            slope: v.f32("max_slope", 45.0).clamp(1.0, 89.0).to_radians(),
            gravity: v.f32("gravity_scale", 1.0),
            reach: v.f32("teleport_range", 8.0).clamp(0.5, 50.0),
            grabs: takes("grabs", "dynamic", "dynamic"),
            climbs: takes("climbs", "marked", "static"),
            grab_by_trigger: v.choice("grab_button", &["squeeze", "trigger"], "squeeze")
                == "trigger",
            launch: v.f32("climb_launch", 1.0).clamp(0.0, 5.0),
        }
    }
}

/// A body lighter than this is in no one's way: the player walks through
/// it, and moves it with a hand.
const LIGHT: f32 = 20.0;

#[derive(Debug, Clone)]
pub struct Body {
    /// Where it stands
    pub feet: Vector<Real>,
    /// Rising is above zero
    pub fall: f32,
    /// What it is thrown sideways at, from a hold let go: the ground ends it
    pub flung: Vector<Real>,
    pub grounded: bool,
    /// How fast it went this step
    pub velocity: Vector<Real>,
    placed: bool,
}

impl Default for Body {
    fn default() -> Self {
        Self {
            feet: Vector::zeros(),
            fall: 0.0,
            flung: Vector::zeros(),
            grounded: false,
            velocity: Vector::zeros(),
            placed: false,
        }
    }
}

/// What a body of this height is swept as: a little short of the head's
/// top, and standing on its feet.
fn capsule(height: f32, radius: f32) -> (Shape, f32) {
    let height = height.clamp(0.5, 2.3);
    let half = (height / 2.0 - radius).max(0.01);
    (Capsule::new_y(half, radius).into(), half + radius)
}

/// What the body meets: nothing it holds, no hand, nothing light.
pub struct Solid<'a> {
    pub bodies: &'a RigidBodySet,
    pub not: &'a [RigidBodyHandle],
}

impl Solid<'_> {
    fn stops(&self, collider: &Collider) -> bool {
        let Some(handle) = collider.parent() else {
            return true;
        };
        if self.not.contains(&handle) {
            return false;
        }
        self.bodies
            .get(handle)
            .is_none_or(|b| !b.is_dynamic() || b.mass() >= LIGHT)
    }
}

impl Body {
    /// Put the player at a place, looking a way, the play space with them.
    pub fn put(&mut self, state: &mut VrState, feet: Vector<Real>, yaw: Option<f32>) -> Pose {
        let was = state.origin;
        let head = standing(&state.head.pose);
        let turned = match yaw {
            // The head looks that way: the play space is turned by the rest
            Some(yaw) => yaw_turn(yaw - yaw_of(&head.rotation)),
            None => state.origin.rotation,
        };
        state.origin = Pose::from_parts((feet - turned * head.translation.vector).into(), turned);
        self.feet = feet;
        self.fall = 0.0;
        self.flung = Vector::zeros();
        self.grounded = false;
        self.placed = true;
        state.origin * was.inverse()
    }

    pub fn placed(&self) -> bool {
        self.placed
    }

    /// Turn about the head, `yaw` to the left. What the play space was
    /// moved by.
    pub fn turn(&self, state: &mut VrState, yaw: f32) -> Pose {
        let head = state.head_in_world().pose.translation;
        let by = head * Pose::from_parts(Translation::identity(), yaw_turn(yaw)) * head.inverse();
        state.origin = by * state.origin;
        by
    }

    /// One step: what the player walked in the room, `walk` metres a second
    /// by a stick, and what gravity does. `pulled` is the way a hand that
    /// holds a wall moves the body this step, in place of both.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        state: &mut VrState,
        physics: &PhysicsSystem,
        tuning: &Tuning,
        walk: Vector<Real>,
        pulled: Option<Vector<Real>>,
        not: &[RigidBodyHandle],
        dt: f32,
    ) {
        let under = |state: &VrState| {
            let head = state.head_in_world().pose.translation.vector;
            vector![head.x, state.origin.translation.y, head.z]
        };
        let stepped = under(state) - self.feet;
        let stepped = vector![stepped.x, 0.0, stepped.z];
        // The stick steers a player who was flung, and doesn't stop them
        let desired = match pulled {
            Some(pull) => {
                self.fall = 0.0;
                self.flung = Vector::zeros();
                stepped + pull
            }
            None => {
                let g = physics.gravity().y * tuning.gravity;
                self.fall = if self.grounded && self.fall <= 0.0 {
                    // Held to the ground, so a slope is followed down
                    g * dt
                } else {
                    (self.fall + g * dt).max(-50.0)
                };
                let level = if self.grounded {
                    walk
                } else {
                    walk + self.flung
                };
                stepped + (level + vector![0.0, self.fall, 0.0]) * dt
            }
        };
        let (shape, middle) = capsule(state.head.pose.translation.y, tuning.radius);
        // The sweep stays this far from what it meets: swept that much
        // higher, the feet are on the ground and not above it
        const SKIN: f32 = 0.01;
        let rise = vector![0.0, middle + SKIN, 0.0];
        let controller = KinematicCharacterController {
            offset: CharacterLength::Absolute(SKIN),
            autostep: (pulled.is_none() && tuning.step > 0.0).then_some(CharacterAutostep {
                max_height: CharacterLength::Absolute(tuning.step),
                min_width: CharacterLength::Absolute(0.1),
                include_dynamic_bodies: false,
            }),
            max_slope_climb_angle: tuning.slope,
            min_slope_slide_angle: tuning.slope,
            // Not while climbing or rising: the ground would hold on
            snap_to_ground: (pulled.is_none() && self.fall <= 0.0)
                .then_some(CharacterLength::Absolute(0.15)),
            ..Default::default()
        };
        let solid = Solid {
            bodies: physics.bodies(),
            not,
        };
        let stops = |_: ColliderHandle, c: &Collider| solid.stops(c);
        let mut ceiling = false;
        let moved = controller.move_shape(
            dt,
            physics.bodies(),
            physics.colliders(),
            physics.queries(),
            &shape,
            &Pose::from_parts((self.feet + rise).into(), Rotation::identity()),
            desired,
            QueryFilter::new().exclude_sensors().predicate(&stops),
            |met| ceiling |= met.hit.normal1.y < -0.5,
        );
        self.grounded = moved.grounded;
        if moved.grounded {
            self.fall = self.fall.min(0.0);
            self.flung = Vector::zeros();
        } else if ceiling {
            self.fall = self.fall.min(0.0);
        }
        self.feet += moved.translation;
        self.velocity = moved.translation / dt.max(1e-4);
        // The head over the feet again, wherever they got to
        let off = self.feet - under(state);
        state.origin.translation.vector += off;
    }

    /// Whether a player of this height fits at a place on the ground.
    pub fn fits(
        &self,
        state: &VrState,
        physics: &PhysicsSystem,
        tuning: &Tuning,
        feet: Vector<Real>,
        not: &[RigidBodyHandle],
    ) -> bool {
        let (shape, middle) = capsule(state.head.pose.translation.y, tuning.radius);
        let solid = Solid {
            bodies: physics.bodies(),
            not,
        };
        let stops = |_: ColliderHandle, c: &Collider| solid.stops(c);
        let mut free = true;
        physics.queries().intersections_with_shape(
            physics.colliders(),
            // Off the ground by more than a slope lifts a round foot
            &Pose::translation(feet.x, feet.y + middle + 0.05, feet.z),
            &shape,
            QueryFilter::new().exclude_sensors().predicate(&stops),
            |_| {
                free = false;
                false
            },
        );
        free
    }
}

/// Where a teleport would land, and the way there.
#[derive(Debug, Clone, Default)]
pub struct Arc {
    pub points: Vec<Vector<Real>>,
    /// The ground it lands on, if a player may stand there
    pub landing: Option<Vector<Real>>,
}

/// Throw a point from a hand and see where it comes down.
pub fn arc(
    state: &VrState,
    physics: &PhysicsSystem,
    body: &Body,
    tuning: &Tuning,
    aim: &Pose,
    not: &[RigidBodyHandle],
) -> Arc {
    const FALL: f32 = 9.81;
    const PART: f32 = 1.0 / 30.0;
    let mut at = aim.translation.vector;
    // Thrown half up, it goes `reach` on level ground
    let mut speed = super::state::forward(aim) * (tuning.reach * FALL).sqrt();
    let solid = Solid {
        bodies: physics.bodies(),
        not,
    };
    let stops = |_: ColliderHandle, c: &Collider| solid.stops(c);
    let filter = QueryFilter::new().exclude_sensors().predicate(&stops);
    let mut arc = Arc {
        points: vec![at],
        landing: None,
    };
    for _ in 0..90 {
        speed.y -= FALL * PART;
        let way = speed * PART;
        let length = way.norm().max(1e-5);
        let ray = Ray::new(Point::from(at), way / length);
        let hit = physics.queries().cast_ray_and_get_normal(
            physics.colliders(),
            &ray,
            length,
            true,
            filter,
        );
        if let Some((_, hit)) = hit {
            let on = ray.point_at(hit.time_of_impact).coords;
            arc.points.push(on);
            let level = hit.normal.y >= tuning.slope.cos();
            if level && body.fits(state, physics, tuning, on, not) {
                arc.landing = Some(on);
            }
            return arc;
        }
        at += way;
        arc.points.push(at);
    }
    arc
}
