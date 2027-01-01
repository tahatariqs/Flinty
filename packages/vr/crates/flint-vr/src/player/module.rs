//! The `vr` script module: the headset, the hands and the player, for a
//! game's own rules. Every function answers in a run with no headset too
//! (as if nothing were held and no one moved), so a script need not ask.

use super::state::{forward, Asked, Buzz, Side, Tracked, VrAsk, VrState};
use super::stats::VrStats;
use crate::profiles::{Act, Kind};
use flint_physics::engine::prelude::*;
use flint_script::api::builder::kind::{Bool, Int, Map, Num, Str};
use flint_script::api::{Call, CallResult, Module};
use flint_script::ScriptModule;
use rhai::Dynamic;

/// The module's name.
pub const MODULE: &str = "vr";

pub struct VrModule;

pub static VR_MODULE: VrModule = VrModule;

const HAND: &str = "\"left\" or \"right\"";

fn side(call: &Call<'_>, name: &str) -> CallResult<Side> {
    Side::parse(name).ok_or_else(|| call.error(format!("no hand is called \"{name}\": {HAND}")))
}

fn array(v: &Vector<Real>) -> Dynamic {
    Dynamic::from_array(v.iter().map(|c| Dynamic::from(*c as f64)).collect())
}

/// Something followed, as a script has it: in the world.
fn place(it: &Tracked, state: &VrState) -> rhai::Map {
    let it = it.seen_from(&state.origin);
    let up = it.pose.rotation * vector![0.0, 1.0, 0.0];
    let mut map = rhai::Map::new();
    map.insert("position".into(), array(&it.pose.translation.vector));
    map.insert("forward".into(), array(&forward(&it.pose)));
    map.insert("up".into(), array(&up));
    map.insert("velocity".into(), array(&it.velocity));
    map.insert("seen".into(), Dynamic::from(it.seen));
    map
}

fn ask<R: Default>(call: &Call<'_>, f: impl FnOnce(&mut Asked) -> R) -> R {
    call.resource::<VrAsk>()
        .map_or_else(R::default, |a| a.with(f))
}

impl ScriptModule for VrModule {
    fn name(&self) -> &'static str {
        MODULE
    }

    fn enabled_when(&self) -> &'static str {
        "the vr package is in the build (every scene)"
    }

    fn declare(&self, m: &mut Module<'_>) {
        declare(m);
    }
}

fn declare(m: &mut Module<'_>) {
    // ── The headset ──
    m.func("vr_active", "Whether this run is played in a headset (a simulated one counts). False on a screen, and every other vr_ function is then harmless: no hand is held, nothing buzzes.")
        .returns(Bool, "true in a headset")
        .run(|call, ()| call.resource::<VrState>().is_some());

    m.func("vr_focused", "Whether the player can play: the headset is worn, and its own menu isn't over the game. Pause on false.")
        .returns(Bool, "true while the game has the headset; false on a screen")
        .run(|call, ()| call.resource::<VrState>().is_some_and(|s| s.focused));

    m.func("vr_head", "Where the player's head is, in the world.")
        .returns(
            Map,
            "#{position, forward, up, velocity, seen}; an empty map on a screen",
        )
        .run(|call, ()| {
            call.resource::<VrState>()
                .map_or_else(rhai::Map::new, |s| place(&s.head, s))
        });

    m.func("vr_recenter", "Lay the play space about the player again: their head is where the room's middle is, looking its way. The player's own way is the menu button held for a second, or both sticks pressed in.")
        .run(|call, ()| ask(call, |a| a.recenter = true));

    m.func("vr_pointer", "Make the HUD a thing to point at: its panel stays where it is, a hand aimed at it is the mouse and that hand's trigger its button, and the sticks and the hands leave the world alone. For a menu; say false as it closes.")
        .arg("on", Bool)
        .run(|call, (on,)| ask(call, |a| a.pointer = Some(on)));

    m.func("vr_stat", "What the headset's frame costs: \"cpu_ms\", \"gpu_ms\" (-1 where the GPU can't be timed), \"wait_ms\", \"scale\" (of each side of the eyes' pictures), \"hertz\", \"frames\" and \"missed\" (refreshes with no new frame).")
        .arg("name", Str)
        .returns(Num, "the number; -1 for a name it hasn't, and on a screen")
        .run(|call, (name,)| call.resource::<VrStats>().map_or(-1.0, |s| s.named(&name)));

    // ── The hands ──
    m.func("vr_hand", "Where a hand is, in the world, as the controller says: not the vr_hand entity's body, which a wall may hold back.")
        .arg("hand", Str)
        .returns(Map, "#{position, forward, up, velocity, seen, controller}: forward is the way it points, controller its name (empty for none); an empty map on a screen")
        .run(|call, (hand,)| {
            let side = side(call, &hand)?;
            Ok(call.resource::<VrState>().map_or_else(rhai::Map::new, |s| {
                let hand = s.hand(side);
                let mut map = place(&hand.grip, s);
                let aim = hand.aim.seen_from(&s.origin).pose;
                map.insert("forward".into(), array(&forward(&aim)));
                map.insert("controller".into(), hand.controller.into());
                map
            }))
        });

    m.func("vr_button", "Whether a hand's button is held, the same name on every controller: \"trigger\", \"squeeze\", \"lower\" (A, X), \"upper\" (B, Y), \"stick_click\", \"menu\", \"view\", \"bumper\", \"extra_lower\" and \"extra_upper\" (a Steam Frame's X and Y), \"up\", \"down\", \"left\", \"right\", \"pad_click\", and what a finger rests on: \"trigger_touch\", \"stick_touch\", \"lower_touch\", \"upper_touch\", \"thumb_rest\". The book's VR page says which controller has which.")
        .arg("hand", Str)
        .arg("button", Str)
        .returns(Bool, "true while it is held")
        .run(|call, (hand, button)| pressed(call, &hand, &button, |h, b| h.held(b)));

    m.func(
        "vr_pressed",
        "Whether a hand's button (vr_button's names) went down this frame.",
    )
    .arg("hand", Str)
    .arg("button", Str)
    .returns(Bool, "true for the frame it went down")
    .run(|call, (hand, button)| pressed(call, &hand, &button, |h, b| h.pressed(b)));

    m.func("vr_value", "How far a hand's \"trigger\" or \"squeeze\" is pulled, or where its \"stick_x\", \"stick_y\", \"pad_x\" or \"pad_y\" is.")
        .arg("hand", Str)
        .arg("name", Str)
        .returns(Num, "0 to 1, or -1 to 1 for a stick or a pad; 0 on a screen")
        .run(|call, (hand, name)| {
            let side = side(call, &hand)?;
            let of: fn(&super::state::HandState) -> f32 = match name.as_str() {
                "trigger" => |h| h.trigger,
                "squeeze" => |h| h.squeeze,
                "stick_x" => |h| h.stick[0],
                "stick_y" => |h| h.stick[1],
                "pad_x" => |h| h.pad[0],
                "pad_y" => |h| h.pad[1],
                other => {
                    return Err(call.error(format!(
                        "no value is called \"{other}\": trigger, squeeze, stick_x, stick_y, pad_x or pad_y"
                    )))
                }
            };
            Ok(call
                .resource::<VrState>()
                .map_or(0.0, |s| of(s.hand(side)) as f64))
        });

    m.func("vr_haptic", "Buzz a hand's controller.")
        .arg("hand", Str)
        .arg("strength", Num)
        .arg("seconds", Num)
        .run(|call, (hand, strength, seconds)| {
            let buzz = Buzz {
                side: side(call, &hand)?,
                strength: strength.clamp(0.0, 1.0) as f32,
                seconds: seconds.clamp(0.0, 10.0) as f32,
                hertz: 0.0,
            };
            ask(call, |a| a.buzzes.push(buzz));
            Ok(())
        });

    m.func(
        "vr_held",
        "What a vr_hand has hold of: a thing, or the wall it climbs.",
    )
    .arg("hand", Str)
    .returns(Int, "its entity, or -1")
    .run(|call, (hand,)| {
        let side = side(call, &hand)?;
        let held = ask(call, |a| a.held[side as usize]);
        Ok(held.map_or(-1, |e| e.raw() as i64))
    });

    m.func("vr_let_go", "Open a vr_hand at the next step, whatever the player's own does: a thing taken from it, a hold that crumbles.")
        .arg("hand", Str)
        .run(|call, (hand,)| {
            let side = side(call, &hand)?;
            ask(call, |a| a.let_go[side as usize] = true);
            Ok(())
        });

    // ── The player ──
    m.func("vr_put", "Put the player's feet at a place, their hands and what those hold with them, still facing the way they do. Writing the vr_rig's transform does the same.")
        .arg("x", Num)
        .arg("y", Num)
        .arg("z", Num)
        .run(|call, (x, y, z)| {
            ask(call, |a| a.put = Some(([x as f32, y as f32, z as f32], None)))
        });

    m.func("vr_put", "The same, with the way they then face.")
        .arg("x", Num)
        .arg("y", Num)
        .arg("z", Num)
        .arg("yaw", Num)
        .run(|call, (x, y, z, yaw)| {
            let yaw = Some((yaw as f32).to_radians());
            ask(call, |a| {
                a.put = Some(([x as f32, y as f32, z as f32], yaw))
            })
        });

    m.func("vr_grounded", "Whether the vr_rig stands on something.")
        .returns(Bool, "false in the air, while climbing and on a screen")
        .run(|call, ()| ask(call, |a| a.grounded));
}

fn pressed(
    call: &Call<'_>,
    hand: &str,
    button: &str,
    is: fn(&super::state::HandState, Act) -> bool,
) -> CallResult<bool> {
    let side = side(call, hand)?;
    let Some(act) = Act::button(button) else {
        let names: Vec<&str> = Act::ALL
            .iter()
            .filter(|a| matches!(a.kind(), Kind::Button | Kind::Value))
            .map(|a| a.name())
            .collect();
        return Err(call.error(format!(
            "no button is called \"{button}\": {}",
            names.join(", ")
        )));
    };
    Ok(call
        .resource::<VrState>()
        .is_some_and(|s| is(s.hand(side), act)))
}
