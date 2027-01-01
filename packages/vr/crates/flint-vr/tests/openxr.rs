//! The package on a real OpenXR runtime, the one the machine has: SteamVR's
//! with a headset, or Monado's with a simulated one. Opt-in, since a
//! machine seldom has either:
//!
//! ```bash
//! SIMULATED_ENABLE=1 XRT_COMPOSITOR_NULL=1 monado-service &
//! cargo test -p flint-vr --features player --test openxr -- --ignored
//! ```
//!
//! What it holds is the whole of the seam with the runtime: its GPU is the
//! one drawn with, its images take both eyes, the window reads one back,
//! the HUD's panel is a layer, and frames are paced and taken.

#![cfg(any(windows, target_os = "linux"))]

mod room;

use flint_vr::player::stats::VrStats;

const CARD: [f32; 3] = [0.2, 1.8, -2.0];

#[test]
#[ignore = "needs an OpenXR runtime"]
fn a_run_on_the_machines_own_runtime() {
    let scene = std::path::Path::new("test.scene.toml");
    for tables in [
        "[vr]\nmode = \"on\"",
        "[vr]\nmode = \"on\"\nfoveation = \"low\"\nscale = \"auto\"",
    ] {
        let (headset, resources) = room::open(tables, scene);
        let mut headset = headset.unwrap().expect("it was asked for");
        let parts = headset.gpu().unwrap().expect("the runtime opens the GPU");
        println!("drawing with {}", parts.adapter.get_info().name);
        let errors = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let heard = errors.clone();
        parts
            .device
            .on_uncaptured_error(std::sync::Arc::new(move |e: wgpu::Error| {
                heard.lock().unwrap().push(e.to_string())
            }));
        let mut run = room::run(&parts.device, &parts.queue, headset, resources, CARD);
        // The session is ready a few frames in
        let mut shown = 0;
        for _ in 0..2000 {
            shown += run.frame(None) as u32;
            assert!(!run.quit);
            if shown == 60 {
                break;
            }
        }
        assert_eq!(shown, 60, "the runtime never showed the game");
        assert_eq!(*errors.lock().unwrap(), Vec::<String>::new());

        let window = room::bright(&run.device, &run.queue, &run.window);
        let eye = run.expected(CARD)[0];
        let stats = run.resources.get::<VrStats>().unwrap().clone();
        let from = {
            // What part of the eye fills the window
            let (e, w) = (
                stats.size.0 as f32 / stats.size.1 as f32,
                room::WINDOW.0 as f32 / room::WINDOW.1 as f32,
            );
            match w > e {
                true => [1.0, e / w],
                false => [w / e, 1.0],
            }
        };
        let want = [0, 1].map(|i| (eye[i] - (1.0 - from[i]) / 2.0) / from[i]);
        let off = [0, 1].map(|i| (window[i] - want[i]).abs());
        assert!(off.iter().all(|o| *o < 0.01), "{window:?} for {want:?}");
        for line in stats.lines("the runtime") {
            println!("{line}");
        }
        let mut report = flint_package::ExitReport::default();
        run.headset.exit_report(&run.resources, &mut report);
        println!("{}", report.lines.join("\n"));
        run.headset.finish();
    }
}
