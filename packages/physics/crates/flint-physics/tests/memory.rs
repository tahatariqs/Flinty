//! What bodies hold in memory, counted at the allocator: the live bytes of
//! physics alone, its entities' own left out. Each scene has a budget, a
//! tenth over what it held when the budget was set: a body's every step
//! reads what it holds, so more of it is slower as well as bigger.
//!
//! ```text
//! cargo test --release -p flint-physics --test memory -- --nocapture
//! ```

use flint_ecs::FlintWorld;
use flint_physics::PhysicsSystem;
use flint_runtime::EventBus;
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicIsize, Ordering::Relaxed};

static LIVE: AtomicIsize = AtomicIsize::new(0);
static PEAK: AtomicIsize = AtomicIsize::new(0);

struct Counting;

fn count(by: isize) {
    let now = LIVE.fetch_add(by, Relaxed) + by;
    PEAK.fetch_max(now, Relaxed);
}

// SAFETY: every call goes straight to `System`, which upholds the
// contract; the counters are atomics that never allocate.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        count(layout.size() as isize);
        unsafe { System.alloc(layout) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        count(layout.size() as isize);
        unsafe { System.alloc_zeroed(layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        // Old and new are both there while one is copied into the other
        count(new_size as isize);
        let moved = unsafe { System.realloc(ptr, layout, new_size) };
        count(-(layout.size() as isize));
        moved
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        count(-(layout.size() as isize));
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static COUNTING: Counting = Counting;

const DT: f64 = 1.0 / 60.0;

fn spawn(world: &mut FlintWorld, name: &str, text: &str) {
    let id = world.spawn(name).unwrap();
    let table: toml::Table = toml::from_str(text).unwrap();
    for (component, data) in table {
        world.set_component(id, &component, data).unwrap();
    }
}

/// `n` half-metre boxes over a floor: in a pile that topples when `gap` is
/// small, each alone on the floor when `layers` is 1.
fn boxes(world: &mut FlintWorld, n: usize, gap: f32, side: usize) {
    spawn(
        world,
        "floor",
        "[transform]\nposition = [0, -0.5, 0]\n[rigidbody]\nbody_type = \"static\"\n\
         [collider]\nshape = \"box\"\nsize = [200, 1, 200]\n",
    );
    for i in 0..n {
        let (x, z, y) = (i % side, (i / side) % side, i / (side * side));
        let lean = (i * 37 % 11) as f32 * 0.02;
        spawn(
            world,
            &format!("box{i}"),
            &format!(
                "[transform]\nposition = [{}, {}, {}]\n[rigidbody]\nbody_type = \"dynamic\"\n\
                 mass = 10\n[collider]\nshape = \"box\"\nsize = [0.5, 0.5, 0.5]\n",
                x as f32 * gap + lean,
                y as f32 * 0.6 + 0.5,
                z as f32 * gap - lean,
            ),
        );
    }
}

/// Physics of a world, and what it holds.
struct Scene {
    name: &'static str,
    bodies: usize,
    world: FlintWorld,
    sys: PhysicsSystem,
    start: isize,
}

impl Scene {
    fn new(name: &'static str, bodies: usize, fill: impl FnOnce(&mut FlintWorld)) -> Self {
        let mut world = FlintWorld::new();
        fill(&mut world);
        let start = LIVE.load(Relaxed);
        PEAK.store(start, Relaxed);
        let mut sys = PhysicsSystem::new();
        sys.initialize(&mut world).unwrap();
        let scene = Self {
            name,
            bodies,
            world,
            sys,
            start,
        };
        scene.tell("made");
        scene
    }

    fn step(&mut self, when: &str, steps: usize) {
        let mut bus = EventBus::new();
        PEAK.store(LIVE.load(Relaxed), Relaxed);
        for _ in 0..steps {
            self.sys
                .fixed_update(&mut self.world, DT, &mut bus)
                .unwrap();
            bus.drain();
        }
        drop(bus);
        self.tell(when);
    }

    /// Fails when a body holds more than `most` bytes, its share of the
    /// contacts and the world included.
    fn within(&self, most: isize) {
        let each = self.held() / self.bodies as isize;
        assert!(
            each <= most,
            "{}: {each} bytes a body, over its budget of {most}",
            self.name
        );
    }

    fn held(&self) -> isize {
        LIVE.load(Relaxed) - self.start
    }

    fn tell(&self, when: &str) {
        eprintln!(
            "{:28} {when:10} {:8.0} KB held, {:6.0} B a body, {:8.0} KB at most",
            self.name,
            self.held() as f64 / 1e3,
            self.held() as f64 / self.bodies as f64,
            (PEAK.load(Relaxed) - self.start) as f64 / 1e3,
        );
    }
}

#[test]
fn bodies_hold() {
    let mut pile = Scene::new("2,000 boxes in a pile", 2000, |w| boxes(w, 2000, 0.6, 10));
    pile.step("fallen", 120);
    pile.within(5000);
    pile.step("settled", 900);
    pile.within(5000);
    drop(pile);

    let mut heap = Scene::new("10,000 boxes close", 10_000, |w| boxes(w, 10_000, 0.6, 10));
    heap.step("a step", 1);
    heap.within(4400);
    drop(heap);

    let mut apart = Scene::new("2,500 boxes apart", 2500, |w| boxes(w, 2500, 2.0, 50));
    apart.step("asleep", 120);
    apart.within(3300);
    drop(apart);

    let mut rag = Scene::new("50 chains of 11", 550, |w| {
        boxes(w, 0, 1.0, 1);
        for c in 0..50 {
            for i in 0..11 {
                let joint = if i == 0 {
                    String::new()
                } else {
                    format!(
                        "[joint]\ntype = \"spherical\"\nparent = \"link{c}_{}\"\n\
                         anchor = [0, 0.2, 0]\nmotor_stiffness = 20\nmotor_damping = 4\n",
                        i - 1
                    )
                };
                spawn(
                    w,
                    &format!("link{c}_{i}"),
                    &format!(
                        "[transform]\nposition = [{}, {}, {}]\n[rigidbody]\nbody_type = \"dynamic\"\n\
                         mass = 2\n[collider]\nshape = \"capsule\"\nsize = [0.15, 0.35, 0.15]\n{joint}",
                        (c % 10) as f32,
                        5.5 - i as f32 * 0.4,
                        (c / 10) as f32,
                    ),
                );
            }
        }
    });
    rag.step("fallen", 120);
    rag.within(4400);
    drop(rag);

    // A rolling ground of half-metre cells
    let side = 200u32;
    let w = side + 1;
    let mut points = Vec::new();
    for z in 0..w {
        for x in 0..w {
            let (fx, fz) = (x as f32 * 0.5 - 50.0, z as f32 * 0.5 - 50.0);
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
    let mut world = FlintWorld::new();
    let ground = world.spawn("ground").unwrap();
    let mut sys = PhysicsSystem::new();
    let start = LIVE.load(Relaxed);
    sys.register_static_solid(ground, points.clone(), triangles.clone(), 0.6, 0.0);
    sys.initialize(&mut world).unwrap();
    sys.fixed_update(&mut world, DT, &mut EventBus::new())
        .unwrap();
    let held = LIVE.load(Relaxed) - start;
    eprintln!("an 80,000-triangle mesh: {:.0} KB held", held as f64 / 1e3);
    assert!(
        held <= 4_600_000,
        "a mesh of 80,000 triangles holds {held} bytes"
    );
}
