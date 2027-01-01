# Virtual Reality

> **Package:** `vr`, a feature package: a game plays in a headset, and has `vr_rig`, `vr_hand`, `vr_grab`, `vr_climb`, the `[vr]` table and the `vr` script module, only when its `[packages]` lists `vr = "*"` ([Packages](packages.md)). It requires the `physics` package, whose bodies its hands are.

The `vr` package plays a game in a headset through [OpenXR](https://www.khronos.org/openxr/), drawn by the same renderer as on a screen. It is made for SteamVR: a Quest, a Pico, an Index or a Vive on a PC, or a Steam Frame, which runs SteamVR itself. It also has a simulated headset, which needs nothing and moves by a file, so a game's VR is played and tested on a machine with no headset.

A game that lists the package still plays on its screen unless a run asks for a headset. Until then no library is looked for and nothing of it runs.

```text
flint play levels/gym.scene.toml --vr          # the headset SteamVR has, or an error
flint play levels/gym.scene.toml --vr auto     # the headset if there is one, else the screen
flint play levels/gym.scene.toml --vr sim      # a simulated one
```

A scene says the same with its `[vr]` table, and the flags go over it:

```toml
[vr]
mode = "auto"         # off (the default), on, auto, sim
scale = "auto"        # of the headset's pixels, each side: 0.25 to 2, or auto
foveation = "off"     # off, low, medium, high
window = "eye"        # what the window shows: eye, camera, off
```

## What Works Where

What has been run, and on what. A row that says *not yet on a headset* is written to the specification and to the maker's documents, and tested as far as a machine with no headset can.

| | Tested on | On a real headset |
|---|---|---|
| The eyes, the HUD's panel, the window, 6DoF head tracking, the frame loop | The simulated headset, and Monado's OpenXR runtime on Linux with Vulkan's validation layer on | not yet |
| SteamVR on Windows and on Linux | Built and run on Linux, where the calls are those Monado runs; on Windows the package's code is compiler-checked, and no game has been built or run | not yet |
| Steam Frame (Linux on ARM) | The package's code is compiler-checked for it; no game has been built or run | not yet |
| Each controller's buttons, pads and haptics | The paths are held to OpenXR's registry (the Steam Frame's to Valve's page); what they do is played in the simulated headset | not yet |
| Hands, grabbing, throwing, climbing, walking, turning, teleporting, recentring | The simulated headset, in physics | not yet |
| Foveation and the resolution that follows the frame rate | The simulated headset, and Monado | not yet |

## Shipping It

- **Windows**: a game ships the Khronos loader, `openxr_loader.dll` (x64), beside its program. It is in the [OpenXR SDK's releases](https://github.com/KhronosGroup/OpenXR-SDK-Source/releases). The player has SteamVR running, or set as the OpenXR runtime in its settings.
- **Linux**: the loader is a system package (`libopenxr-loader1` on Debian and Ubuntu), or `libopenxr_loader.so.1` beside the game's other libraries.
- The headset is drawn to through Vulkan, so a headset run uses Vulkan whatever the game uses on a screen, on the graphics card the headset is on.

## A Seat, or a Body

A scene needs nothing for a headset. With no `vr_rig` the head moves about the scene's own camera, whatever moves that: a cockpit, a diorama, a game made for the screen. `[vr] follow` says whether the floor stays level as the camera tilts (`yaw`, the default) or tilts with it (`full`). The controllers are a gamepad to the game's [input bindings](input.md), so a game made for a pad plays.

A player with a body is an entity with a `vr_rig`, and each hand one with a `vr_hand`:

```toml
[entities.player]
archetype = "vr_player"
transform = { position = [0.0, 0.0, 3.0] }

[entities.right_hand]
archetype = "vr_hand"
vr_hand = { side = "right" }
bounds = { min = [-0.04, -0.03, -0.06], max = [0.04, 0.03, 0.06] }

[entities.left_hand]
archetype = "vr_hand"
vr_hand = { side = "left" }
bounds = { min = [-0.04, -0.03, -0.06], max = [0.04, 0.03, 0.06] }
```

The rig's `transform.position` is where the player's feet are. It starts them there and the package writes it back each step, so a script reads it for where they are. Writing it puts them elsewhere, and so does `vr_put`.

The body is a capsule as tall as the head is high. What the player walks in their own room it walks too, and a wall that stops it stops the play space with it, so a head can't be put through one.

## One Frame

```mermaid
flowchart TB
    wait["the headset says when to start<br/>its poses and buttons are read"] --> pre["PreScripts<br/>a turn, a teleport, a hand that closes"]
    pre --> scr["scripts run"]
    scr --> fixed
    subgraph fixed["each fixed step: one a frame of the headset's"]
        direction TB
        body["the player's body walks, climbs or falls<br/>and the play space goes with it"] --> hands["each hand is asked for the speed<br/>that brings it to the player's own"]
        hands --> box["Box3D steps"]
    end
    fixed --> eyes["the left eye, the right eye<br/>one shadow and one exposure for both"]
    eyes --> hud["the HUD, on a panel"]
    hud --> win["the window"]
    class wait,pre,body,hands,win pkg
    class box,eyes,hud kernel
    class scr you
```

<p class="diagram-key"><span class="pkg">the vr package</span><span class="kernel">physics and the renderer</span><span class="you">your scripts</span></p>

While a headset is worn its refresh paces the game, and physics steps with it, so a hand is never a step behind.

## Moving: `vr_rig`

- **`move`**: `smooth` walks by the stick of `move_hand`; `teleport` throws an arc while a stick is held forward and lands where it ends as the stick comes back; `both` (the default) walks with one hand and teleports with the other. A teleport lands only on ground the player fits on and could walk up (`max_slope`).
- **`direction`**: forward is where the `head` looks (the default), or where the `hand` points.
- **`turn`**: `snap` by `snap_degrees` (the default), `smooth` at `turn_speed`, or `none`.
- **`speed`**, **`radius`**, **`step_height`**, **`max_slope`** and **`gravity_scale`** are the body's.
- **`enabled = false`** holds the player where they are, for a cutscene or a seat.

The menu button held for a second, or both sticks pressed in, lays the play space about the player again (`[vr] recenter_hold`), and `vr_recenter()` does it from a script.

## Hands: `vr_hand`

A hand is a dynamic `rigidbody` with a `collider`. Each step Box3D moves it toward the player's own, with at most `force` newtons and `torque` newton metres. So a table stops it, a door gives way to it, and a heavy thing comes slowly or not at all. What is seen is its children's or its own: a model hangs under it, and `offset` and `turn` fit it to the controller.

Closing the hand (`vr_rig.grab_button`, the squeeze) takes the nearest thing within `reach` of its `palm`. What is held moves with the hand as one rigid thing with both their weights. A second hand on it steers it by the line between the two, with the strength of both. Opening the hand throws it as fast as the hand went at its quickest just before.

`vr_rig.grabs` says what may be taken: any `dynamic` body (the default), only what is `marked` with a `vr_grab`, or `none`. A `vr_grab` also says how:

```toml
[entities.hammer]
vr_grab = { hold = "handle", handle = [0.0, 0.0, 0.12], two_handed = false }
```

`hold = "handle"` brings the handle to the palm; `free` (the default) holds it where it was touched. `throw_scale` is how much of the hand's speed it keeps, and it slips out when the player's hand is `break_distance` away.

## Climbing: `vr_climb`

A collider with a `vr_climb` is one a hand can hang from. Closing on it holds the hand there, and moving the arm then moves the player. The last hand to close is the one that pulls. Letting go of the last hold throws the player on at the speed they pulled themselves (`climb_launch`). A hold that moves (a lift, a swinging beam) takes the climber with it. `vr_rig.climbs = "static"` makes everything that stands still a hold.

## Controllers

A script and a binding ask for the same names on every controller:

| Name | Steam Frame | Index | Quest 2, 3, 3S, Pro | Pico Neo3, 4, 4 Ultra | Vive wand |
|---|---|---|---|---|---|
| `trigger`, `squeeze` | trigger, grip | trigger, grip | trigger, grip | trigger, grip | trigger, grip button |
| stick | stick | stick | stick | stick | the pad |
| `lower`, `upper` | right A, B; left pad down, up | A, B | right A, B; left X, Y | right A, B; left X, Y | none |
| `menu` | right menu | none | left menu | left menu (Neo3 both) | menu |
| `view`, `bumper`, `extra_lower`, `extra_upper` | left view, bumpers, right X, Y | | | | |
| `up`, `down`, `left`, `right` | left pad | | | | |
| pad | | trackpad | | | |
| `trigger_touch`, `stick_touch`, `lower_touch`, `upper_touch` | yes | yes | yes | yes | stick alone |

SteamVR's own binding screen can change any of them for a player, and shows an unlisted controller to the game as one of these.

As a gamepad the left hand is the left stick, trigger and bumper (its squeeze), the right hand the right ones, and the letters are the letters.

## Scripts

The `vr` module:

- `vr_active()`, `vr_focused()`: in a headset, and the player can play (pause when they can't).
- `vr_head()`, `vr_hand(hand)`: `#{position, forward, up, velocity, seen}` in the world; a hand's has its `controller` too.
- `vr_button(hand, name)`, `vr_pressed(hand, name)`, `vr_value(hand, name)`.
- `vr_haptic(hand, strength, seconds)`.
- `vr_held(hand)`, `vr_let_go(hand)`.
- `vr_put(x, y, z)` and `vr_put(x, y, z, yaw)`, `vr_grounded()`, `vr_recenter()`.
- `vr_pointer(on)`: for a menu. The HUD's panel stays still, the hand aimed at it is the mouse and its trigger the button.
- `vr_stat(name)`: what a frame costs.

Every one is harmless on a screen, where no hand is held and nothing moves. The events reach `on_event(name, data)`: `vr_grabbed`, `vr_released`, `vr_climbing` and `vr_let_go` with `data.hand` and `data.entity`, and `vr_teleported`.

```rhai
fn on_event(name, data) {
    if name == "vr_grabbed" {
        vr_haptic(data.hand, 0.5, 0.05);
    }
}
```

## The Simulated Headset

`--vr sim` with `--vr-track <file>` moves the head and the hands by keys in time. Places are metres in the player's own room, turns are degrees up, left and tilted left:

```toml
size = [640, 720]     # each eye's pixels

[[key]]
time = 0.0
head = [0, 1.7, 0]
right = [0.2, 1.1, -0.3]

[[key]]
time = 0.5
right = [0.25, 0.98, -0.5]
right_squeeze = 1.0
right_buttons = ["lower"]
left_stick = [0, 1]
```

A place and a turn are reached evenly between the keys that name them. A squeeze, a trigger, a stick or a button changes at its key. `flint playtest` takes the flags too, so a climb is a test:

```text
flint playtest packages/vr/examples/hand_room/hand_room.scene.toml --vr sim \
  --vr-track packages/vr/examples/hand_room/playtests/tour.track.toml \
  --test-script packages/vr/examples/hand_room/playtests/referee.rhai \
  --timeout 20
```

That is the package's example, a room with a beanbag to throw, a hammer, a beam for two hands, a barrel too heavy to lift and a wall to climb.

## Speed

`--exit-after` and `--perf` end a headset run with what it cost: each eye's CPU time, the GPU's, and the refreshes missed.

- **`scale = "auto"`** lowers the eyes' resolution when the GPU nears the refresh, and raises it again when there is room. Most games want it.
- **`foveation`** draws each eye at fewer pixels and its middle again in full: `low` draws 72 in a hundred of the pixels, `medium` 50, `high` 32. It costs the scene's meshes once more for each eye, so it gains where the GPU is short of pixels and loses where the CPU is short of time. The edge of a lens is blurred anyway; `high` can be seen.
- The window's `eye` is a copy of what is drawn already. `camera` draws the scene a third time.
- Shadows, skinning, particles and the exposure are worked out once for both eyes. Each eye is a pass of its own.
