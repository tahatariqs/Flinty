//! What a heavy scene costs a step, and what it holds in memory: the
//! numbers a change of physics engine is judged by. `--ignored`, run with
//! `--release`, one thread:
//!
//! ```text
//! cargo test --release -p flint-physics load_ -- --ignored --nocapture --test-threads=1
//! ```
//!
//! The scenes are the ones a physics sandbox is made of: a pile of boxes
//! that falls and settles, a crowd of ragdolls, a rain of balls on a
//! triangle mesh, and a big heap asleep. Each is made through the same
//! components a game writes, so the numbers hold the sync as well as the
//! solver.

use super::*;
use flint_runtime::EventBus;

const DT: f64 = 1.0 / 60.0;

fn spawn(world: &mut FlintWorld, name: &str, text: &str) -> EntityId {
    let id = world.spawn(name).unwrap();
    let table: toml::Table = toml::from_str(text).unwrap();
    for (component, data) in table {
        world.set_component(id, &component, data).unwrap();
    }
    id
}

fn floor(world: &mut FlintWorld) {
    spawn(
        world,
        "floor",
        "[transform]\nposition = [0, -0.5, 0]\n[rigidbody]\nbody_type = \"static\"\n\
         [collider]\nshape = \"box\"\nsize = [200, 1, 200]\n",
    );
}

/// This process's resident memory, in MB (Linux; 0 elsewhere).
#[allow(clippy::disallowed_methods)] // no game's file: the kernel's
fn resident_mb() -> f64 {
    std::fs::read_to_string("/proc/self/statm")
        .ok()
        .and_then(|s| s.split_whitespace().nth(1)?.parse::<f64>().ok())
        .map_or(0.0, |pages| pages * 4096.0 / 1e6)
}

/// Step `sys` for `steps` and say what the steps cost: the engine's own
/// share, which the F3 panel shows, and the whole fixed step's.
fn run(name: &str, world: &mut FlintWorld, sys: &mut PhysicsSystem, steps: usize) {
    let mut bus = EventBus::new();
    let (mut engine, mut whole) = (Vec::new(), Vec::new());
    for _ in 0..steps {
        let t = std::time::Instant::now();
        sys.fixed_update(world, DT, &mut bus).unwrap();
        whole.push(t.elapsed().as_secs_f64() * 1e3);
        engine.push(f64::from(sys.stats().step_ms.unwrap_or(0.0)));
        bus.drain();
    }
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
    let top = |v: &[f64]| v.iter().copied().fold(0.0, f64::max);
    let stats = sys.stats();
    eprintln!(
        "{name}: engine {:.3} ms a step (worst {:.3}), whole fixed step {:.3} ms (worst {:.3}); \
         {} awake, {} asleep, {} contact pairs",
        mean(&engine),
        top(&engine),
        mean(&whole),
        top(&whole),
        stats.awake,
        stats.asleep,
        stats.contact_pairs,
    );
}

/// `n` half-metre boxes in columns over a floor, each a little off the one
/// below so the heap topples.
fn boxes(world: &mut FlintWorld, n: usize) {
    let side = 10;
    for i in 0..n {
        let (x, z, y) = (i % side, (i / side) % side, i / (side * side));
        let lean = (i * 37 % 11) as f32 * 0.02;
        spawn(
            world,
            &format!("box{i}"),
            &format!(
                "[transform]\nposition = [{}, {}, {}]\n[rigidbody]\nbody_type = \"dynamic\"\n\
                 mass = 10\n[collider]\nshape = \"box\"\nsize = [0.5, 0.5, 0.5]\n",
                x as f32 * 0.6 + lean,
                y as f32 * 0.6 + 0.5,
                z as f32 * 0.6 - lean,
            ),
        );
    }
}

#[test]
#[ignore]
fn load_box_pile() {
    for n in [500, 2000] {
        let mut world = FlintWorld::new();
        let mut sys = PhysicsSystem::new();
        floor(&mut world);
        boxes(&mut world, n);
        sys.initialize(&mut world).unwrap();
        run(&format!("{n} boxes falling"), &mut world, &mut sys, 120);
        run(&format!("{n} boxes settling"), &mut world, &mut sys, 900);
        run(&format!("{n} boxes settled"), &mut world, &mut sys, 120);
    }
}

/// A person of eleven capsules and ten joints at `at`, dropped from there.
fn ragdoll(world: &mut FlintWorld, name: &str, at: [f32; 3]) {
    // part, parent, centre, size (diameter, height), joint type, anchor in
    // the part's own frame, limits
    type Part = (
        &'static str,
        &'static str,
        [f32; 3],
        [f32; 2],
        &'static str,
        [f32; 3],
        &'static str,
    );
    let parts: [Part; 11] = [
        ("pelvis", "", [0.0, 1.0, 0.0], [0.26, 0.3], "", [0.0; 3], ""),
        (
            "chest",
            "pelvis",
            [0.0, 1.35, 0.0],
            [0.28, 0.4],
            "spherical",
            [0.0, -0.18, 0.0],
            "",
        ),
        (
            "head",
            "chest",
            [0.0, 1.75, 0.0],
            [0.2, 0.25],
            "spherical",
            [0.0, -0.15, 0.0],
            "",
        ),
        (
            "arm_l",
            "chest",
            [0.25, 1.35, 0.0],
            [0.1, 0.32],
            "spherical",
            [0.0, 0.16, 0.0],
            "",
        ),
        (
            "fore_l",
            "arm_l",
            [0.25, 1.05, 0.0],
            [0.09, 0.3],
            "hinge",
            [0.0, 0.15, 0.0],
            "limits = [-140, 0]",
        ),
        (
            "arm_r",
            "chest",
            [-0.25, 1.35, 0.0],
            [0.1, 0.32],
            "spherical",
            [0.0, 0.16, 0.0],
            "",
        ),
        (
            "fore_r",
            "arm_r",
            [-0.25, 1.05, 0.0],
            [0.09, 0.3],
            "hinge",
            [0.0, 0.15, 0.0],
            "limits = [-140, 0]",
        ),
        (
            "thigh_l",
            "pelvis",
            [0.1, 0.65, 0.0],
            [0.14, 0.42],
            "spherical",
            [0.0, 0.21, 0.0],
            "",
        ),
        (
            "shin_l",
            "thigh_l",
            [0.1, 0.23, 0.0],
            [0.11, 0.42],
            "hinge",
            [0.0, 0.21, 0.0],
            "limits = [0, 140]",
        ),
        (
            "thigh_r",
            "pelvis",
            [-0.1, 0.65, 0.0],
            [0.14, 0.42],
            "spherical",
            [0.0, 0.21, 0.0],
            "",
        ),
        (
            "shin_r",
            "thigh_r",
            [-0.1, 0.23, 0.0],
            [0.11, 0.42],
            "hinge",
            [0.0, 0.21, 0.0],
            "limits = [0, 140]",
        ),
    ];
    for (part, parent, centre, [d, h], joint, anchor, limits) in parts {
        let joint = if joint.is_empty() {
            String::new()
        } else {
            format!(
                "[joint]\ntype = \"{joint}\"\nparent = \"{name}_{parent}\"\n\
                 anchor = [{}, {}, {}]\naxis = [1, 0, 0]\n{limits}\n\
                 motor_stiffness = 20\nmotor_damping = 4\n",
                anchor[0], anchor[1], anchor[2]
            )
        };
        spawn(
            world,
            &format!("{name}_{part}"),
            &format!(
                "[transform]\nposition = [{}, {}, {}]\n[rigidbody]\nbody_type = \"dynamic\"\n\
                 mass = 7\n[collider]\nshape = \"capsule\"\nsize = [{d}, {h}, {d}]\n{joint}",
                at[0] + centre[0],
                at[1] + centre[1],
                at[2] + centre[2],
            ),
        );
    }
}

#[test]
#[ignore]
fn load_ragdolls() {
    for n in [20, 100] {
        let mut world = FlintWorld::new();
        let mut sys = PhysicsSystem::new();
        floor(&mut world);
        for i in 0..n {
            let (x, z) = ((i % 10) as f32 * 0.9, (i / 10) as f32 * 0.9);
            ragdoll(&mut world, &format!("r{i}"), [x, 1.0 + (i % 3) as f32, z]);
        }
        sys.initialize(&mut world).unwrap();
        run(
            &format!("{n} ragdolls ({} joints)", sys.joint_count()),
            &mut world,
            &mut sys,
            300,
        );
        // Each joint's two anchors together: how far apart the worst is
        let worst = world
            .entities_with_component("transform")
            .iter()
            .filter_map(|&id| world.get_world_position(id))
            .map(|p| p.y)
            .fold(f32::MAX, f32::min);
        eprintln!("  lowest part at y = {worst:.3}");
    }
}

/// A rolling ground of `side` x `side` cells, half a metre each.
fn ground_mesh(side: u32) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    let w = side + 1;
    let half = side as f32 * 0.25;
    let mut points = Vec::new();
    for z in 0..w {
        for x in 0..w {
            let (fx, fz) = (x as f32 * 0.5 - half, z as f32 * 0.5 - half);
            points.push([fx, (fx * 0.4).sin() * (fz * 0.3).cos(), fz]);
        }
    }
    let mut triangles = Vec::new();
    for z in 0..side {
        for x in 0..side {
            let a = z * w + x;
            triangles.push([a, a + w, a + 1]);
            triangles.push([a + 1, a + w, a + w + 1]);
        }
    }
    (points, triangles)
}

#[test]
#[ignore]
fn load_balls_on_a_mesh() {
    let mut world = FlintWorld::new();
    let mut sys = PhysicsSystem::new();
    let ground = world.spawn("ground").unwrap();
    let (points, triangles) = ground_mesh(200);
    let before = resident_mb();
    sys.register_static_solid(ground, points, triangles, 0.6, 0.0);
    eprintln!(
        "an 80,000-triangle mesh collider: {:.1} MB",
        resident_mb() - before
    );
    for i in 0..1000 {
        let (x, z) = ((i % 32) as f32 * 0.7 - 11.0, (i / 32) as f32 * 0.7 - 11.0);
        spawn(
            &mut world,
            &format!("ball{i}"),
            &format!(
                "[transform]\nposition = [{x}, {}, {z}]\n[rigidbody]\nbody_type = \"dynamic\"\n\
                 [collider]\nshape = \"{}\"\nsize = [0.4, 0.4, 0.4]\n",
                2.0 + (i % 5) as f32,
                if i % 2 == 0 { "sphere" } else { "box" },
            ),
        );
    }
    sys.initialize(&mut world).unwrap();
    run("1000 balls and boxes on a mesh", &mut world, &mut sys, 300);
}

#[test]
#[ignore]
fn load_queries() {
    let mut world = FlintWorld::new();
    let mut sys = PhysicsSystem::new();
    let ground = world.spawn("ground").unwrap();
    let (points, triangles) = ground_mesh(200);
    sys.register_static_solid(ground, points, triangles, 0.6, 0.0);
    boxes(&mut world, 1000);
    sys.initialize(&mut world).unwrap();
    sys.step(&mut world, DT);
    let n = 100_000;
    let options = QueryOptions::new();
    let t = std::time::Instant::now();
    let mut hits = 0;
    for i in 0..n {
        let (x, z) = (
            (i % 300) as f32 * 0.15 - 22.0,
            (i / 300) as f32 * 0.13 - 21.0,
        );
        hits += usize::from(
            sys.raycast_with([x, 20.0, z], [0.1, -1.0, 0.05], 50.0, &options)
                .is_some(),
        );
    }
    eprintln!(
        "rays: {:.0} ns each ({hits} of {n} hit)",
        t.elapsed().as_secs_f64() / n as f64 * 1e9
    );
    let n = 20_000;
    let t = std::time::Instant::now();
    let mut hits = 0;
    for i in 0..n {
        let (x, z) = ((i % 150) as f32 * 0.3 - 22.0, (i / 150) as f32 * 0.3 - 21.0);
        hits += usize::from(
            sys.sphere_cast([x, 20.0, z], [0.1, -1.0, 0.05], 50.0, 0.3, &options)
                .is_some(),
        );
    }
    eprintln!(
        "sphere casts: {:.0} ns each ({hits} of {n} hit)",
        t.elapsed().as_secs_f64() / n as f64 * 1e9
    );
}

/// What bodies hold in memory: many boxes, each with its body and collider,
/// and many copies of one mesh.
#[test]
#[ignore]
fn load_memory() {
    let mut world = FlintWorld::new();
    boxes(&mut world, 10_000);
    let mut sys = PhysicsSystem::new();
    let before = resident_mb();
    sys.initialize(&mut world).unwrap();
    let made = resident_mb();
    sys.step(&mut world, DT);
    eprintln!(
        "10,000 boxes: {:.1} MB made, {:.1} MB after a step",
        made - before,
        resident_mb() - before
    );

    let (positions, triangles) = ground_mesh(20);
    let mesh = Arc::new(ColliderMesh {
        positions,
        triangles,
    });
    let mut world = FlintWorld::new();
    let mut sys = PhysicsSystem::new();
    for i in 0..1000 {
        let id = spawn(
            &mut world,
            &format!("rock{i}"),
            &format!(
                "[transform]\nposition = [{}, 0, {}]\n[rigidbody]\nbody_type = \"static\"\n\
                 [collider]\nshape = \"mesh\"\n",
                (i % 32) as f32 * 12.0,
                (i / 32) as f32 * 12.0
            ),
        );
        sys.set_collider_mesh(id, mesh.clone());
    }
    let before = resident_mb();
    let t = std::time::Instant::now();
    sys.initialize(&mut world).unwrap();
    eprintln!(
        "1000 static copies of an 800-triangle mesh: {:.1} MB, made in {:.0} ms",
        resident_mb() - before,
        t.elapsed().as_secs_f64() * 1e3
    );
}

/// Two thousand boxes alone, with a hash of where each ends: the run that a
/// change to memory is held to (the same speed, and the same motion to the
/// bit).
#[test]
#[ignore]
fn load_ab() {
    use std::hash::{Hash, Hasher};
    let mut world = FlintWorld::new();
    let mut sys = PhysicsSystem::new();
    floor(&mut world);
    boxes(&mut world, 2000);
    sys.initialize(&mut world).unwrap();
    let mut bus = EventBus::new();
    for (phase, steps) in [("falling", 120), ("settling", 900), ("settled", 240)] {
        let t = std::time::Instant::now();
        for _ in 0..steps {
            sys.fixed_update(&mut world, DT, &mut bus).unwrap();
            bus.drain();
        }
        eprint!(
            "{phase} {:.4} ",
            t.elapsed().as_secs_f64() * 1e3 / steps as f64
        );
    }
    let mut hash = std::collections::hash_map::DefaultHasher::new();
    for &id in world.entities_with_component("transform") {
        let t = world.get_transform(id).unwrap();
        for v in [t.position.x, t.position.y, t.position.z] {
            v.to_bits().hash(&mut hash);
        }
        t.effective_quat().map(f32::to_bits).hash(&mut hash);
    }
    eprintln!("hash {:016x}", hash.finish());
}
