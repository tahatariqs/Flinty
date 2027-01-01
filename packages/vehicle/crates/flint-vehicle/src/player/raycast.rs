//! Wheels as rays: each one's ray finds the ground, its spring holds the
//! chassis off it, and its tyre pushes along and across it. The body is
//! driven by impulses the step about to run integrates.
//!
//! Ported from Rapier 0.22's `DynamicRayCastVehicleController`
//! (<https://github.com/dimforge/rapier>, Apache-2.0, Copyright Dimforge),
//! itself Bullet's `btRaycastVehicle` (zlib, Copyright Erwin Coumans), and
//! changed to Flint's physics (ADR 0147). The handling is meant to stay
//! what it was there to the number: `model.rs`'s tuning was measured on it.

use flint_physics::engine::prelude::*;

/// How much of a side push's height over the ground tips the chassis.
const ROLL_INFLUENCE: f32 = 0.1;
/// The share of a sideways slide a tyre takes off in a step.
const SIDE_DAMPING: f32 = 0.2;
/// What a free wheel's spin keeps each step.
const SPIN_KEPT: f32 = 0.99;

/// How a wheel is sprung.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct WheelTuning {
    /// The spring's push per metre it is pressed, per kilogram of chassis.
    pub suspension_stiffness: Real,
    /// Its damping while it is being pressed.
    pub suspension_compression: Real,
    /// Its damping while it lets go.
    pub suspension_damping: Real,
    /// How far it goes either side of its rest length, m.
    pub max_suspension_travel: Real,
    /// A scale on the tyre's hold sideways.
    pub side_friction_stiffness: Real,
    /// The tyre's most push, against what the spring presses it down with.
    pub friction_slip: Real,
    /// The spring's most push, N.
    pub max_suspension_force: Real,
}

/// A wheel of a [`RaycastVehicle`]: where it is on the chassis, what it is
/// asked for, and what its last ray saw.
#[derive(Copy, Clone, Debug)]
pub struct Wheel {
    /// Where its spring is fixed, in the chassis' frame.
    attach: Point<Real>,
    /// The way its spring points, in the chassis' frame.
    down: Vector<Real>,
    /// Its axle, in the chassis' frame.
    axle: Vector<Real>,
    pub suspension_rest_length: Real,
    pub max_suspension_travel: Real,
    pub max_suspension_force: Real,
    pub suspension_stiffness: Real,
    pub damping_compression: Real,
    pub damping_relaxation: Real,
    pub radius: Real,
    pub friction_slip: Real,
    pub side_friction_stiffness: Real,
    /// Its steering angle, radians.
    pub steering: Real,
    /// The push asked of it along its heading, N.
    pub engine_force: Real,
    /// The most a brake takes off in a step, N s.
    pub brake: Real,
    /// How far it has turned on its axle, radians.
    pub rotation: Real,
    /// What it turned in the last step.
    spin: Real,
    seen: RayInfo,
    down_ws: Vector<Real>,
    axle_ws: Vector<Real>,
    /// One over how squarely the spring stands on the ground.
    lean: Real,
    /// How fast the spring is opening, m/s.
    opening: Real,
    /// The spring's push, N.
    load: Real,
    forward_impulse: Real,
    side_impulse: Real,
}

/// What a wheel's ray saw, in the world.
#[derive(Copy, Clone, Debug, Default)]
pub struct RayInfo {
    pub contact_normal_ws: Vector<Real>,
    pub contact_point_ws: Point<Real>,
    pub suspension_length: Real,
    /// Where the ray began: the spring's fixed end.
    pub hard_point_ws: Point<Real>,
    pub is_in_contact: bool,
    pub ground_object: Option<ColliderHandle>,
}

impl Wheel {
    pub fn raycast_info(&self) -> &RayInfo {
        &self.seen
    }

    /// Follow the chassis, before the ray.
    fn place(&mut self, chassis: &Isometry<Real>) {
        self.seen.is_in_contact = false;
        self.seen.hard_point_ws = chassis * self.attach;
        self.down_ws = chassis * self.down;
        let steered = Rotation::new(-self.down_ws * self.steering);
        self.axle_ws = steered * (chassis * self.axle);
    }

    /// Send its ray down and read the spring off what it met.
    fn cast(
        &mut self,
        chassis: &RigidBody,
        colliders: &ColliderSet,
        queries: &Queries,
        filter: QueryFilter,
    ) {
        let reach = self.suspension_rest_length + self.radius;
        let ray = Ray::new(self.seen.hard_point_ws, self.down_ws * reach);
        self.seen.contact_point_ws = ray.point_at(1.0);
        let hit = queries.cast_ray_and_get_normal(colliders, &ray, 1.0, true, filter);
        self.seen.ground_object = hit.as_ref().map(|(collider, _)| *collider);
        let Some((ground, mut hit)) = hit else {
            // In the air: the spring at rest
            self.seen.suspension_length = self.suspension_rest_length;
            self.seen.contact_normal_ws = -self.down_ws;
            self.opening = 0.0;
            self.lean = 1.0;
            return;
        };
        if hit.time_of_impact == 0.0 {
            // It starts inside: the face it would come in through, from the
            // other end, stands in for the ground's
            let back = Ray::new(ray.point_at(1.0), -ray.dir);
            let met = colliders[ground].cast_ray_and_get_normal(&back, 1.0, false);
            if let Some(met) = met {
                hit.normal = -met.normal;
            }
            if hit.normal == Vector::zeros() {
                hit.normal = -self.down_ws;
            }
        }
        self.seen.is_in_contact = true;
        self.seen.contact_normal_ws = hit.normal;
        self.seen.contact_point_ws = ray.point_at(hit.time_of_impact);
        self.seen.suspension_length = (hit.time_of_impact * reach - self.radius).clamp(
            self.suspension_rest_length - self.max_suspension_travel,
            self.suspension_rest_length + self.max_suspension_travel,
        );
        let square = hit.normal.dot(&self.down_ws);
        if square >= -0.1 {
            self.opening = 0.0;
            self.lean = 10.0;
        } else {
            let away = chassis.velocity_at_point(&self.seen.contact_point_ws);
            self.lean = -1.0 / square;
            self.opening = hit.normal.dot(&away) * self.lean;
        }
    }

    /// The spring's push under a chassis of `mass`, N.
    fn spring(&self, mass: Real) -> Real {
        if !self.seen.is_in_contact {
            return 0.0;
        }
        let pressed = self.suspension_rest_length - self.seen.suspension_length;
        let damping = if self.opening < 0.0 {
            self.damping_compression
        } else {
            self.damping_relaxation
        };
        let push = self.suspension_stiffness * pressed * self.lean - damping * self.opening;
        (push * mass).max(0.0)
    }
}

/// A dynamic body on wheels that are rays.
pub struct RaycastVehicle {
    chassis: RigidBodyHandle,
    wheels: Vec<Wheel>,
    /// Each wheel's heading and axle along the ground, from the last step.
    along: Vec<(Vector<Real>, Vector<Real>)>,
}

impl RaycastVehicle {
    /// Of the body `chassis`, whose +Y is its up and Z its length.
    pub fn new(chassis: RigidBodyHandle) -> Self {
        Self {
            chassis,
            wheels: Vec::new(),
            along: Vec::new(),
        }
    }

    /// Put a wheel on: its spring fixed at `attach` and pointing `down`,
    /// turning about `axle`, all in the chassis' frame.
    pub fn add_wheel(
        &mut self,
        attach: Point<Real>,
        down: Vector<Real>,
        axle: Vector<Real>,
        suspension_rest_length: Real,
        radius: Real,
        tuning: &WheelTuning,
    ) {
        self.wheels.push(Wheel {
            attach,
            down,
            axle,
            suspension_rest_length,
            max_suspension_travel: tuning.max_suspension_travel,
            max_suspension_force: tuning.max_suspension_force,
            suspension_stiffness: tuning.suspension_stiffness,
            damping_compression: tuning.suspension_compression,
            damping_relaxation: tuning.suspension_damping,
            radius,
            friction_slip: tuning.friction_slip,
            side_friction_stiffness: tuning.side_friction_stiffness,
            steering: 0.0,
            engine_force: 0.0,
            brake: 0.0,
            rotation: 0.0,
            spin: 0.0,
            seen: RayInfo::default(),
            down_ws: down,
            axle_ws: axle,
            lean: 0.0,
            opening: 0.0,
            load: 0.0,
            forward_impulse: 0.0,
            side_impulse: 0.0,
        });
    }

    pub fn wheels(&self) -> &[Wheel] {
        &self.wheels
    }

    pub fn wheels_mut(&mut self) -> &mut [Wheel] {
        &mut self.wheels
    }

    /// One step of `dt` seconds: the rays, the springs, then the tyres, as
    /// impulses on the chassis.
    pub fn update_vehicle(
        &mut self,
        dt: Real,
        bodies: &mut RigidBodySet,
        colliders: &ColliderSet,
        queries: &Queries,
        filter: QueryFilter,
    ) {
        let chassis = &bodies[self.chassis];
        let mass = chassis.mass();
        for wheel in &mut self.wheels {
            wheel.place(chassis.position());
            wheel.cast(chassis, colliders, queries, filter);
            wheel.load = wheel.spring(mass);
        }

        let chassis = &mut bodies[self.chassis];
        for wheel in &self.wheels {
            if wheel.engine_force > 0.0 {
                chassis.wake_up();
            }
            let push = wheel.load.min(wheel.max_suspension_force) * dt;
            let impulse = wheel.seen.contact_normal_ws * push;
            chassis.apply_impulse_at_point(impulse, wheel.seen.contact_point_ws, false);
        }

        self.grip(bodies, colliders, dt);

        let chassis = &bodies[self.chassis];
        for wheel in &mut self.wheels {
            if wheel.seen.is_in_contact {
                let normal = wheel.seen.contact_normal_ws;
                let ahead = chassis.position() * Vector::z();
                let ahead = ahead - normal * ahead.dot(&normal);
                let vel = chassis.velocity_at_point(&wheel.seen.hard_point_ws);
                wheel.spin = ahead.dot(&vel) * dt / wheel.radius;
            }
            wheel.rotation += wheel.spin;
            wheel.spin *= SPIN_KEPT;
        }
    }

    /// The tyres: what each one wants to push along and across its heading,
    /// cut to what its spring presses it down with.
    fn grip(&mut self, bodies: &mut RigidBodySet, colliders: &ColliderSet, dt: Real) {
        self.along.clear();
        self.along
            .resize(self.wheels.len(), (Vector::zeros(), Vector::zeros()));
        let chassis = &bodies[self.chassis];
        let on_ground = self.wheels.iter().filter(|w| w.seen.is_in_contact).count();
        let mut sliding = false;
        let mut kept = vec![1.0; self.wheels.len()];
        for (i, wheel) in self.wheels.iter_mut().enumerate() {
            (wheel.side_impulse, wheel.forward_impulse) = (0.0, 0.0);
            let Some(ground) = wheel.seen.ground_object else {
                continue;
            };
            let ground = colliders[ground].parent().map(|b| &bodies[b]);
            let (at, normal) = (wheel.seen.contact_point_ws, wheel.seen.contact_normal_ws);
            let unit = |v: Vector<Real>| v.try_normalize(1.0e-5).unwrap_or_else(Vector::zeros);
            let axle = unit(wheel.axle_ws - normal * wheel.axle_ws.dot(&normal));
            let ahead = unit(normal.cross(&axle));
            self.along[i] = (ahead, axle);

            // Sideways, against a body that may itself give
            let giving = ground.filter(|b| b.is_dynamic());
            let slide = axle.dot(&relative_velocity(chassis, giving, &at));
            let gives = yielding(chassis, &at, &axle)
                + giving.map_or(0.0, |body| yielding(body, &at, &axle));
            wheel.side_impulse = -SIDE_DAMPING * slide * inv(gives) * wheel.side_friction_stiffness;

            // Along, by the engine or else the brake
            wheel.forward_impulse = if wheel.engine_force != 0.0 {
                wheel.engine_force * dt
            } else {
                let roll = ahead.dot(&relative_velocity(chassis, ground, &at));
                let gives = yielding(chassis, &at, &ahead)
                    + ground.map_or(0.0, |body| yielding(body, &at, &ahead));
                (-roll / gives / on_ground as Real).clamp(-wheel.brake, wheel.brake)
            };

            let most = wheel.load * dt * wheel.friction_slip;
            let wanted = (wheel.forward_impulse * 0.5).hypot(wheel.side_impulse);
            if wanted * wanted > most * most {
                sliding = true;
                kept[i] = most * inv(wanted);
            }
        }
        if sliding {
            for (wheel, kept) in self.wheels.iter_mut().zip(&kept) {
                if wheel.side_impulse != 0.0 && *kept < 1.0 {
                    wheel.forward_impulse *= kept;
                    wheel.side_impulse *= kept;
                }
            }
        }

        let chassis = &mut bodies[self.chassis];
        let up = chassis.position() * Vector::y();
        for (wheel, (ahead, axle)) in self.wheels.iter().zip(&self.along) {
            let at = wheel.seen.contact_point_ws;
            if wheel.forward_impulse != 0.0 {
                chassis.apply_impulse_at_point(ahead * wheel.forward_impulse, at, false);
            }
            if wheel.side_impulse != 0.0 {
                // Nearer the centre's height, so a corner tips it less
                let under = up.dot(&(at - chassis.center_of_mass()));
                let at = at - up * (under * (1.0 - ROLL_INFLUENCE));
                chassis.apply_impulse_at_point(axle * wheel.side_impulse, at, false);
            }
        }
    }
}

fn inv(x: Real) -> Real {
    if x == 0.0 {
        0.0
    } else {
        1.0 / x
    }
}

/// How fast `body` goes past `ground` at `at`.
fn relative_velocity(
    body: &RigidBody,
    ground: Option<&RigidBody>,
    at: &Point<Real>,
) -> Vector<Real> {
    let under = ground.map_or_else(Vector::zeros, |b| b.velocity_at_point(at));
    body.velocity_at_point(at) - under
}

/// How much velocity along `dir` a unit impulse along it at `at` gives
/// `body` there: nothing for one that isn't dynamic.
fn yielding(body: &RigidBody, at: &Point<Real>, dir: &Vector<Real>) -> Real {
    if !body.is_dynamic() {
        return 0.0;
    }
    let turn = (at - body.center_of_mass()).cross(dir);
    inv(body.mass()) + turn.dot(&(body.world_inv_inertia() * turn))
}
