# box3d-rust, as Flint carries it

[box3d-rust](https://github.com/larsbrubaker/box3d-rust) is Lars Brubaker's
Rust port of Erin Catto's [Box3D](https://github.com/erincatto/box3d). This is
0.5.0 at `5853c045df86f112c8215fcfa0946fcf38354eac` (MIT, `LICENSE`), the
library alone: its demo, tests, fixtures, benches, ghost oracle, ragdoll
`human`, `determinism` scenes and `dynamic_mover` are left out.

Flint's physics engine (ADR 0147). `packages/physics/crates/flint-physics` is
the one crate that names it.

## What differs

1. **A mesh and a height field are shared, not copied** (`shape/mod.rs`,
   `shape/lifecycle.rs`, `shape/geometry_set.rs`, `contact/update.rs`,
   `recording/snapshot/pod_contacts.rs`). `ShapeGeometry::Mesh` and
   `HeightField` hold an `Arc` of their data, and `create_shared_mesh_shape`
   and `create_shared_height_field_shape` take one. Upstream clones a shape
   for every contact it updates, and with it the whole mesh: 1,000 balls on
   an 80,000-triangle mesh took 240 ms a step, and take 2.7 ms.
2. **Joint drives** (`joint/drive.rs`, and a few lines each in
   `prismatic.rs`, `revolute.rs`, `spherical.rs` and `types.rs`).
   `joint_set_drive` gives a joint a stiffness and a damping toward a target
   along its one axis, per unit of mass or not, with a most force. Upstream's
   springs have a cap on a revolute joint alone, and a spherical joint's
   turns it about every axis at once.
3. **A spherical joint swung all the way back** keeps a finite twist axis
   (`joint/spherical.rs`, one `min`): upstream divides by nothing there.

4. **Height fields that go on in the next one** (`height_field/neighbors.rs`,
   `contact/mesh_neighbors.rs`, `contact/mesh_triangles.rs`).
   `HeightFieldData::seamless` says the ground doesn't end at the field's
   border, so a ball rolling from one terrain tile to the next isn't thrown
   by the border's edge. Off, a field is upstream's.
5. **The debug walks stay in debug builds** (`world/validate.rs`,
   `island.rs`): `validate_solver_sets` and `validate_island` return at once
   in a release build, as C's do. Upstream's walk every body, joint and
   contact each step and each time one is made: a fifth of the step of 2,000
   boxes.
6. **A compound shape's data is a pointer** (`shape/mod.rs`): inline it made
   every shape, a ball's too, 496 bytes.

Upstream's own tests pass with all six. To move to a newer box3d-rust, make
these changes to its checkout, run its tests, and copy `src` here without the
folders and the `*_tests` files named above.
