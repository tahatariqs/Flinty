// The Hand Room's referee (ADR 0148): what the simulated tour
// (tour.track.toml) is held to.
//
//   flint playtest packages/vr/examples/hand_room/hand_room.scene.toml --vr sim \
//     --vr-track packages/vr/examples/hand_room/playtests/tour.track.toml \
//     --test-script packages/vr/examples/hand_room/playtests/referee.rhai \
//     --timeout 20
//
//   - the beanbag is taken, comes up with the hand, is thrown at better than
//     4 m/s, and knocks a block off the plinth;
//   - the left stick walks the player to the wall, and it stops them;
//   - the climb is hand over hand: four holds, the feet never falling
//     between them, and ends with the player standing on the ledge;
//   - the arc lands them on the floor again;
//   - each hand's body ends where the player's own hand is.

const LEDGE = 2.4;         // m: the ledge's top
const END = 10.5;          // s: a second after the arc lands

let grabbed = [];
let released = [];
let climbed = [];
let landed = 0;
let highest_bag = 0.0;
let fastest_bag = 0.0;
let wall_x = 0.0;
let on_ledge = false;
let fell_in_climb = 0.0;
let high = 0.0;
let last_z = 0.0;
let done = false;

fn on_event(name, data) {
    if name == "vr_grabbed" {
        grabbed.push(entity_name(data.entity));
    } else if name == "vr_released" {
        released.push(entity_name(data.entity));
    } else if name == "vr_climbing" {
        climbed.push(entity_name(data.entity));
    } else if name == "vr_teleported" {
        landed += 1;
    }
}

fn r3(x) {
    (x * 1000.0).round() / 1000.0
}

fn off(side) {
    let hand = vr_hand(side);
    let at = get_position(get_entity(`${side}_hand`));
    let p = hand.position;
    sqrt((p[0] - at.x) * (p[0] - at.x) + (p[1] - at.y) * (p[1] - at.y) + (p[2] - at.z) * (p[2] - at.z))
}

fn on_update() {
    if done {
        return;
    }
    let t = total_time();
    if !vr_active() {
        done = true;
        test_fail("no headset: run it with --vr sim --vr-track");
        return;
    }
    let player = get_position(get_entity("player"));
    let bag = get_position(get_entity("beanbag"));
    if bag.y > highest_bag {
        highest_bag = bag.y;
    }
    let speed = (bag.z - last_z).abs() / delta_time();
    last_z = bag.z;
    if t > 1.5 && t < 2.2 && speed > fastest_bag {
        fastest_bag = speed;
    }
    if t < 4.0 {
        wall_x = player.x;
    }
    if t > 4.1 && t < 7.7 {
        if player.y > high {
            high = player.y;
        } else if high - player.y > fell_in_climb {
            fell_in_climb = high - player.y;
        }
    }
    if t > 8.3 && t < 9.2 && vr_grounded() && (player.y - global::LEDGE).abs() < 0.03 {
        on_ledge = true;
    }
    if t < global::END {
        return;
    }
    done = true;
    let down = 0;
    for i in 1..7 {
        if get_position(get_entity(`block_${i}`)).y < 0.9 {
            down += 1;
        }
    }
    test_log("grabbed", grabbed);
    test_log("climbed", climbed);
    test_log("bag_highest_m", r3(highest_bag));
    test_log("bag_fastest_m_s", r3(fastest_bag));
    test_log("blocks_down", down);
    test_log("stopped_at_wall_x", r3(wall_x));
    test_log("climbed_to_m", r3(high));
    test_log("slipped_m", r3(fell_in_climb));
    test_log("ends_at", [r3(player.x), r3(player.y), r3(player.z)]);
    test_log("hands_off_m", [r3(off("left")), r3(off("right"))]);
    if grabbed != ["beanbag"] || released != ["beanbag"] {
        test_fail(`took ${grabbed} and let go of ${released}, not the beanbag once`);
    } else if highest_bag < 1.45 || fastest_bag < 4.0 {
        test_fail(`the beanbag rose to ${r3(highest_bag)} m and flew at ${r3(fastest_bag)} m/s`);
    } else if down < 1 {
        test_fail("no block was knocked down");
    } else if wall_x > -1.9 || wall_x < -2.11 {
        test_fail(`the player stopped at x = ${r3(wall_x)}, not at the wall`);
    } else if climbed != ["hold_1", "hold_2", "hold_3", "rail_left"] {
        test_fail(`climbed ${climbed}`);
    } else if fell_in_climb > 0.02 {
        test_fail(`slipped ${r3(fell_in_climb)} m while climbing`);
    } else if !on_ledge {
        test_fail("never stood on the ledge");
    } else if landed != 1 || player.y.abs() > 0.03 || player.x < -1.0 {
        test_fail(`the arc landed ${landed} times, and the player is at ${r3(player.x)}, ${r3(player.y)}`);
    } else if off("left") > 0.02 || off("right") > 0.02 {
        test_fail("a hand is not where the player's is");
    } else {
        test_pass();
    }
}
