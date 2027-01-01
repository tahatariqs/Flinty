# ADR 0148: A headset is a package behind one seam, drawn an eye at a time

Status: accepted, 2027-01-01.

## Context

A game for a headset wants the scene drawn twice from two places the runtime
names late, at a pace the runtime sets, into pictures the runtime owns, on a
graphics device the runtime chooses. It wants hands, not a pointer. And most
games on Flint have none of it, and must not pay for it.

The headsets that matter are those SteamVR drives: Quest, Pico, Index and
Vive from a PC, and the Steam Frame, which runs SteamVR on its own Linux.
Meta's and Pico's own stores are not a target, so there is no Android build
for them.

What was looked at:

- **OpenXRS** (the `openxr` crate, 0.23) covers what is needed: the loader
  looked for at run time, Vulkan sessions with the device made through
  OpenXR, actions, haptics, quad layers, the refresh rate, every controller
  of the list but the Steam Frame's as a typed extension, and room to ask for
  that one by name. There is nothing to bind by hand.
- **wgpu 30** takes a Vulkan device and images made elsewhere (`wgpu-hal`),
  which is how the runtime's pictures are drawn to with no copy. It has no
  variable-rate shading and no fragment density map, so the foveation OpenXR
  drives (`XR_FB_foveation`) can't be used. It has multiview.
- **Multiview** draws both eyes in one pass. Every scene shader of Flint's,
  its packages' and a game's own reads one camera from a uniform and would
  read one of two; every intermediate picture (depth, bloom, SSAO, each
  style's) would become an array; 40-odd pipelines would have a second form.
  What it saves is the second eye's recording on the CPU. Measured on a
  four-core Linux container (release, 2027-01-01): 1.5 ms of a frame for 400
  meshes of their own materials, 8 ms for 2,000. It saves the GPU no pixels.

## Decision

1. **The kernel has a seam, and no headset.** `flint_package::Headset` is a
   trait with the frame's moments (begin, place the camera, draw, the window,
   the HUD, end), and a package's `HeadsetPoint` opens one. The player holds an
   `Option` of it: in a game with none each moment is that one test, no
   thread, library, buffer or pipeline is made, and the frame is what it was.
   A build may leave the package out altogether.
2. **The renderer draws an eye as it draws a split screen**: `encode_eye`
   takes a view, an off-centre projection and a target. Shadows are cast once,
   for a camera that holds both eyes; skinning, particles and the exposure are
   worked out once. Each eye is otherwise a view of its own, so every style,
   package and custom shader draws in a headset as it stands.
3. **Foveation is two views**: the whole eye small, and its middle, where the
   lens is sharp, again at full size. It needs nothing of the GPU and works on
   every headset. `low`, `medium` and `high` draw 72, 50 and 32 in a hundred
   of the pixels, for the meshes drawn once more. On a software GPU, 400
   meshes at 1024 a side took 345 ms without it and 316, 233 and 193 with: the
   share saved is the lesson, not the times.
4. **The resolution follows the frame rate** (`scale = "auto"`) in six steps
   made from the GPU's own timestamps, the refreshes missed where it has none.
5. **The headset paces the game.** The frame waits where the runtime says, and
   physics takes whole steps of the headset's refresh and never fewer than 60
   a second, so a hand is where the player's is on the frame it is drawn.
6. **The runtime is a trait too** (`player/runtime.rs`), with two: OpenXR, and
   a simulated headset moved by a file. Recentring, eyes, hands, HUD and window
   are written once, over either. A playtest walks, grabs and climbs on a
   machine with no GPU.
7. **Hands are bodies, asked each step for the speed that brings them to the
   player's own**, no faster than their force allows. A hand and what it holds
   are driven as one rigid thing, by a weld (`PhysicsSystem::hold`). Springs
   were not taken: they lag behind a fast hand or shake a light one.
8. **The player's body is the walker's sweep under the head**, not a dynamic
   body: a player who falls over is ill. A wall stops it and the play space
   with it.
9. **Controllers are a table** (`profiles.rs`), one row each, held to the
   OpenXR registry by a test. The same names reach scripts from all of them,
   and a gamepad to the bindings a game already has.

## Not done, and what is not known

- **Nothing here has run on a headset.** It runs on the simulated one and on
  Monado's OpenXR runtime with its null compositor, on a software Vulkan, with
  the validation layer silent. SteamVR, every real controller, haptics, comfort
  and real frame times are to be checked by hand; the book's page has the list.
- Single-pass multiview, for the reason above. It is the next thing to do when
  a game with many hundred meshes in view is short of CPU on a headset.
- Eye-tracked foveation: the middle stays the lens's, not the gaze's.
- Hand tracking without controllers, and finger poses from an Index.
- A standalone build for Meta's or Pico's stores.
