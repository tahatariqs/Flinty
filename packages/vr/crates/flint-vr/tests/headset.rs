//! The simulated headset, drawn with a GPU: what each eye sees, what the
//! window shows, and that none of it is made again from frame to frame.
//! Without an adapter each test prints a note and passes.

#[path = "../../../../../crates/flint-render/tests/shared_gpu/mod.rs"]
mod shared_gpu;

mod room;

use flint_vr::player::sim::Sim;
use flint_vr::player::stats::VrStats;
use flint_vr::player::VrHeadset;
use room::{bright, Run};

const CARD: [f32; 3] = [0.35, 1.9, -2.0];

/// A run in the simulated headset, its head turned and moved by `track`.
fn run(lease: &shared_gpu::Lease, tables: &str, track: &str) -> Run {
    let track = flint_vr::player::sim::Track::parse(track).unwrap();
    let tables: toml::Table = toml::from_str(tables).unwrap();
    let settings = flint_vr::player::settings::Settings::read(&tables, None);
    let mut resources = flint_package::Resources::default();
    let headset = VrHeadset::new(Box::new(Sim::new(track)), settings, &mut resources);
    let gpu = lease.gpu;
    room::run(&gpu.device, &gpu.queue, Box::new(headset), resources, CARD)
}

fn sim(run: &Run) -> &Sim {
    let headset = run.headset.as_any().downcast_ref::<VrHeadset>().unwrap();
    headset.runtime().as_any().downcast_ref().unwrap()
}

macro_rules! gpu_or_skip {
    () => {
        match shared_gpu::lease() {
            Some(lease) => lease,
            None => {
                eprintln!("no GPU adapter; skipping");
                return;
            }
        }
    };
}

/// The head begins level, so it is where the room's middle is, then turns,
/// leans and tilts.
const LOOK: &str = r#"
    size = [512, 480]
    [[key]]
    time = 0
    head = [0, 1.65, 0]
    [[key]]
    time = 1
    head = [0.2, 1.5, 0.1]
    head_turn = [10, -12, 20]
"#;

fn near(got: [f32; 2], want: [f32; 2]) -> bool {
    (got[0] - want[0]).abs() < 0.004 && (got[1] - want[1]).abs() < 0.004
}

#[test]
fn each_eye_sees_the_card_where_its_own_lens_puts_it() {
    let lease = gpu_or_skip!();
    for tables in ["", "[vr]\nscale = 1.5", "[vr]\nfoveation = \"medium\""] {
        let mut run = run(&lease, tables, LOOK);
        for frame in 0..3 {
            assert!(run.frame(Some(0.5)), "the window shows the eye");
            let want = run.expected(CARD);
            let pictures = &sim(&run).pictures;
            let got = [0, 1].map(|i| bright(&run.device, &run.queue, &pictures[i]));
            for eye in 0..2 {
                assert!(
                    near(got[eye], want[eye]),
                    "{tables} frame {frame} eye {eye}: {:?} for {:?}",
                    got[eye],
                    want[eye]
                );
            }
            // The card is two metres off: the eyes differ by their distance
            assert!(got[0][0] - got[1][0] > 0.01, "{got:?}");
        }
    }
}

#[test]
fn the_window_shows_the_left_eyes_middle() {
    let lease = gpu_or_skip!();
    let mut run = run(&lease, "", LOOK);
    run.frame(Some(0.5));
    let eye = run.expected(CARD)[0];
    let window = bright(&run.device, &run.queue, &run.window);
    // 512x480 into 640x360: the whole width, and 0.6 of the height
    let want = [eye[0], (eye[1] - 0.2) / 0.6];
    let off = [0, 1].map(|i| (window[i] - want[i]).abs());
    assert!(off.iter().all(|o| *o < 0.01), "{window:?} for {want:?}");
}

#[test]
fn a_window_may_show_the_scene_or_nothing() {
    let lease = gpu_or_skip!();
    let mut camera = run(&lease, "[vr]\nwindow = \"camera\"", LOOK);
    assert!(!camera.frame(Some(0.1)), "the player draws the scene");
    let mut off = run(&lease, "[vr]\nwindow = \"off\"\nhud = false", LOOK);
    assert!(off.frame(Some(0.1)));
    let lit = room::pixels(&off.device, &off.queue, &off.window)
        .chunks_exact(4)
        .any(|p| p[0] as u32 + p[1] as u32 + p[2] as u32 > 0);
    assert!(!lit);
}

#[test]
fn nothing_is_made_again_while_a_headset_is_worn() {
    let lease = match shared_gpu::lease_alone() {
        Some(lease) => lease,
        None => return,
    };
    let mut run = run(&lease, "", LOOK);
    for _ in 0..3 {
        run.frame(Some(1.0 / 90.0));
    }
    let before = flint_render::gpu_counts::totals();
    for _ in 0..5 {
        run.frame(Some(1.0 / 90.0));
    }
    let made = flint_render::gpu_counts::totals().since(&before);
    assert_eq!(
        (made.buffers, made.bind_groups, made.textures),
        (0, 0, 0),
        "{made:?}"
    );
    let stats = run.resources.get::<VrStats>().unwrap();
    assert_eq!(stats.frames, 8);
    assert_eq!(sim(&run).shown, 8);
    assert!(sim(&run).panel.is_some(), "the HUD has its panel");
}

#[test]
fn recentring_puts_the_head_at_the_scenes_camera() {
    let lease = gpu_or_skip!();
    let mut run = run(
        &lease,
        "",
        "size = [64, 64]\n[[key]]\ntime = 0\nhead = [3, 1.2, 4]\nhead_turn = [0, 70, 0]",
    );
    run.frame(Some(0.1));
    // Wherever in the room the player sits, they begin where the scene's
    // camera is, looking its way
    let eye = run.camera.position;
    assert!(eye.x.abs() < 1e-4 && (eye.y - 1.65).abs() < 1e-4 && eye.z.abs() < 1e-4);
    assert!(run.camera.target.z < -0.999, "{:?}", run.camera.target);
}
