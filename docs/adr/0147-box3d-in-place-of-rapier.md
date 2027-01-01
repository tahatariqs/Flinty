# ADR 0147: Physics is Box3D, carried in the tree, behind Flint's own bodies and colliders

Status: accepted, 2027-01-01.

## Context

Flint's physics was Rapier 0.22. The games this engine is for want many
bodies at once, heaps that come to rest and stay there, ragdolls with
driven joints, and the same on a phone. Measured on a four-core Linux
machine, a heap of 2,000 boxes was still awake under Rapier 0.22 after 17
seconds, at 18 ms a step and 23 ms with Flint's own passes: more than a
60 Hz frame for a heap nobody touches.

[Box3D](https://github.com/erincatto/box3d) is Erin Catto's 3D successor to
Box2D: soft contacts solved in sub-steps, contacts solved four or eight at a
time (AVX2, NEON, wasm SIMD), islands that sleep.
[box3d-rust](https://github.com/larsbrubaker/box3d-rust) is its Rust port,
with no C to build, so it goes wherever Flint does.

What the audit of box3d-rust 0.5.0 found that a game would meet:

1. **A mesh shape is copied for every contact it is updated in**, its whole
   vertex list with it: 1,000 balls on an 80,000-triangle mesh took 240 ms a
   step.
2. **Joint motors have a strength limit on a hinge alone**, and a ball
   joint's spring turns it about every axis at once.
3. **A ball is thrown at the seam between two height fields**, since each
   border is an edge. Terrain is tiles.
4. **Release builds walk every body, joint and contact** each step and at
   each creation, to check them. C's do so in debug builds alone.
5. **A shape is 496 bytes**, more than half of it room for a compound's tree
   that a box never uses.
6. **Worker threads make a step slower** (5.7 ms to 11 with four, at 2,000
   boxes): every stage of every sub-step waits on a thread pool.
7. Its CI runs Linux and Windows. Nothing says Android or macOS.

## Decision

1. **Box3D replaces Rapier whole.** No switch between the two: every test of
   physics, vehicles, flight and walking would have to hold for both.
2. **box3d-rust is carried in `vendor/box3d-rust`**, at a named commit, with
   the library alone and our changes listed in its README. Points 1 to 5
   above are fixed there. A published crate can't carry them, and a fork on
   GitHub is one more thing a game's build fetches. It is no workspace
   member: not linted, formatted or tested as Flint's.
3. **Flint keeps bodies, colliders and joints of its own**
   (`flint_physics::engine`), and `engine/solver.rs` alone talks to Box3D.
   Box3D's world is ids and free functions, each change taking effect at
   once; Flint's passes and packages are written against a body that is read
   and changed between steps, a collider with its own place on its body, and
   handles that outlive a change of shape. What changed goes in as a step
   begins; what moved comes back as it ends.
4. **Rays, sweeps and overlaps are answered by Flint** over Box3D's trees,
   against Flint's own shapes, so a cylinder is round to a ray though the
   solver meets a prism, and layers and sensors mean what they meant.
5. **The character controller and the raycast vehicle are ported from
   Rapier**, rule for rule (Apache-2.0, said in `engine/character.rs` and
   flint-vehicle's `player/raycast.rs`). Box3D has a mover, but a game's walk
   and its cars were tuned to these.
6. **No scene changes.** Every component, field, script function and default
   stays. `flint_physics::rapier`, which packages in Rust could reach, is
   `flint_physics::engine`.

## Measured

Release, four cores, one thread, 60 Hz; the same scenes
(`load_tests.rs`) on the commit before and after. "Whole" is the fixed step
with Flint's passes, "engine" the solver's share. Milliseconds a step, mean.

| Scene | Rapier, engine / whole | Box3D, engine / whole |
|---|---|---|
| 500 boxes falling (2 s) | 1.39 / 1.95 | 0.91 / 1.09 |
| 500 boxes at rest | 0.044 / 0.55 | 0.001 / 0.035 |
| 2,000 boxes falling (2 s) | 8.6 / 13.2 | 5.2 / 7.5 |
| 2,000 boxes settling (15 s, asleep by the end with Box3D) | 16.9 / 21.8 | 3.7 / 5.3 |
| 2,000 boxes after 17 s | 18.0 / 22.9, 1,899 awake | 0.014 / 0.20, none awake |
| 20 ragdolls, 200 driven joints | 0.62 / 0.92 | 0.68 / 0.84 |
| 100 ragdolls, 1,000 driven joints | 4.2 / 7.4 | 3.6 / 5.1 |
| 1,000 balls and boxes on an 80,000-triangle mesh | 7.4 / 9.5 | 2.8 / 3.5 |
| 5,000 still trunks on a terrain, 4 balls rolling (`still_forest_cost`) | 0.015-0.026 (#1962) | 0.014 / 0.016 |

| | Rapier | Box3D |
|---|---|---|
| A ray | 853 ns | 730 ns |
| A sphere cast | 18.6 us | 4.5 us |
| An 80,000-triangle mesh collider | 16.7 MB | 11.2 MB |
| 10,000 boxes a tenth of a metre apart, after a step | 57 MB | 68 MB, since 40 MB (below) |
| 1,000 copies of one mesh, made in | 42 ms | 5 ms |

## Checked on

- Linux x86-64: every test of the packages that build on physics, and the
  player's.
- ARM (the processor of phones and new Macs): flint-physics' tests and
  box3d-rust's own, built for 64-bit ARM Linux and run emulated, NEON and
  all.
- Windows: flint-physics' tests, built for it and run under Wine.
- Android (64 and 32 bit), macOS (Intel and Apple silicon) and the web: they
  compile. None has run on a device yet.

## Alternatives considered

- **A newer Rapier.** A smaller change, not measured here: the engine asked
  for is Box3D.
- **Box3D's C through a binding.** The reference, and its threads work; it
  needs a C toolchain for every target, an NDK for Android and something
  else again for the web.
- **box3d-rust as a git dependency.** Findings 1 to 5 would stay until
  upstream took them.
- **Flint's passes written straight against Box3D's ids.** Less memory (each
  body and collider is held twice now), but the sync passes, four packages
  and their tests would all have been rewritten at once, and a game's Rust
  would name box3d-rust.

## Consequences

- **Memory per body was up by a fifth** (1.1 KB a box, with its contacts):
  each body and collider has a record on each side. It is down by half since,
  at the same speed or better and the same motion to the bit: what Flint kept
  twice is kept once, and box3d-rust's arrays hold what they use
  (`vendor/box3d-rust/README.md`, 7 to 10). Bytes held, counted at the
  allocator (`tests/memory.rs`), before and after:

  | Scene | Before | After |
  |---|---|---|
  | 2,000 boxes in a heap, asleep | 17.3 MB | 9.1 MB |
  | 10,000 boxes a tenth of a metre apart, after a step | 83.2 MB | 39.6 MB |
  | 2,500 boxes apart, asleep | 17.5 MB | 7.4 MB |
  | 50 ragdolls, 500 driven joints | 3.4 MB | 2.2 MB |
  | An 80,000-triangle mesh collider | 7.7 MB | 4.2 MB |

  Tried or looked at, and left out: a pool for the solver's scratch (it is
  freed after every step; a pool would hold it always), sharing the boxes'
  shapes further (Box3D shares equal hulls already, Flint's share is 40
  bytes), 16-bit rotations in a contact (the motion would differ), trimming
  the contacts' free slots (one in ten, soon used again).
- **What is fixed always stops a body**, `ccd` or not. A game that relied on
  tunnelling through a thin static wall has a wall now.
- **A small bounce is none**: a landing slower than 0.35 m/s doesn't bounce,
  which is part of why heaps rest.
- **A body rests about 5 mm over a mesh or a terrain** (Box3D's
  `B3_MESH_REST_OFFSET`).
- **A motor's `acceleration` model reads weaker on a light limb hung off its
  centre**; `motor_model = "force"` is the one for a limb that lifts.
- **A very tall terrain tile is coarser to physics**: heights are 16 bits of
  the tile's own range, 1.4 cm a step at 900 m.
- **Replays don't carry over.** A recorded input script plays, but a heap
  falls another way than it did under Rapier. The same build still gives the
  same run every time.
- **Updating box3d-rust is a job**: apply the README's list to the newer
  checkout, run its tests, copy `src`.
- **The next gain is threads**: the narrow phase, a quarter of a busy step,
  touches each contact alone and could be shared out with one wait a step.
