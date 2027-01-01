// The Hand Room's own rules (ADR 0148): a buzz for what a hand takes, a count
// of the blocks knocked down, and a card that says what the buttons do. The
// walking, the hands and the climbing are the vr package's.

let down = 0;

fn on_event(name, data) {
    if name == "vr_grabbed" || name == "vr_climbing" {
        vr_haptic(data.hand, 0.5, 0.05);
    } else if name == "vr_released" || name == "vr_let_go" {
        vr_haptic(data.hand, 0.2, 0.03);
    }
}

fn on_update() {
    down = 0;
    for i in 1..7 {
        let block = get_entity(`block_${i}`);
        // Off the plinth, whose top is at 1 m
        if block >= 0 && get_position(block).y < 0.9 {
            down += 1;
        }
    }
}

fn on_draw_ui() {
    let w = 430.0;
    let x = (screen_width() - w) / 2.0;
    let y = screen_height() - 128.0;
    draw_rect(x, y, w, 104.0, 0.06, 0.07, 0.09, 0.72);
    draw_text(x + 20.0, y + 16.0, `Blocks down: ${down} of 6`, 22.0, 1.0, 0.82, 0.45, 1.0);
    let held = [];
    for hand in ["left", "right"] {
        let it = vr_held(hand);
        if it >= 0 {
            held.push(entity_name(it));
        }
    }
    let line = if held.len() == 2 {
        `Holding: ${held[0]}, ${held[1]}`
    } else if held.len() == 1 {
        `Holding: ${held[0]}`
    } else if vr_active() {
        "Grip to hold, left stick to walk, right to turn"
    } else {
        "Put a headset on: flint play <scene> --vr"
    };
    draw_text(x + 20.0, y + 58.0, line, 17.0, 0.92, 0.94, 0.96, 1.0);
}
