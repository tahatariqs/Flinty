//! What a headset's frame costs, and how many pixels that leaves room for.
//!
//! A frame late to a headset is seen in the head, not only counted, so what
//! matters is the share of a refresh a frame takes: the processor's from the
//! runtime's turn to the frame handed back, the GPU's from the first eye's
//! first pass to the last's last ([`GpuClock`]). [`Steps`] holds the GPU's
//! under the refresh by drawing fewer pixels, a step at a time.

use flint_render::gpu_counts::{CountedBuffer, CountedDevice};
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::Arc;

/// The frame, and the run so far: a run resource beside
/// [`VrState`](super::state::VrState). Milliseconds.
#[derive(Debug, Clone, Default)]
pub struct VrStats {
    pub frames: u64,
    /// Refreshes that came with no new frame of ours to show
    pub missed: u64,
    /// Waited for the runtime's turn
    pub wait_ms: f32,
    /// From the turn to the frame handed back
    pub cpu_ms: f32,
    /// Encoding each eye, and submitting it
    pub eye_ms: [f32; 2],
    /// Both eyes on the GPU; `None` where it can't be timed
    pub gpu_ms: Option<f32>,
    /// How many of the eye's pixels are drawn, on each side
    pub scale: f32,
    pub size: (u32, u32),
    pub hertz: f32,
    sums: Sums,
}

#[derive(Debug, Clone, Default)]
struct Sums {
    cpu: f64,
    gpu: f64,
    gpu_frames: u64,
    eyes: [f64; 2],
}

impl VrStats {
    /// A frame is over.
    pub(crate) fn frame(&mut self) {
        self.frames += 1;
        self.sums.cpu += self.cpu_ms as f64;
        for (sum, eye) in self.sums.eyes.iter_mut().zip(self.eye_ms) {
            *sum += eye as f64;
        }
        if let Some(gpu) = self.gpu_ms {
            self.sums.gpu += gpu as f64;
            self.sums.gpu_frames += 1;
        }
    }

    /// The run, for its exit report.
    pub fn lines(&self, name: &str) -> Vec<String> {
        let n = self.frames.max(1) as f64;
        let gpu = match self.sums.gpu_frames {
            0 => "the GPU untimed".to_string(),
            n => format!("GPU {:.2} ms", self.sums.gpu / n as f64),
        };
        vec![
            format!(
                "vr: {name}, {} frames at {:.0} Hz, {} refreshes missed",
                self.frames, self.hertz, self.missed
            ),
            format!(
                "vr: a frame took CPU {:.2} ms (the eyes {:.2} and {:.2}), {gpu}, of {:.2} ms; {}x{} an eye at {:.0}%",
                self.sums.cpu / n,
                self.sums.eyes[0] / n,
                self.sums.eyes[1] / n,
                1000.0 / self.hertz.max(1.0),
                self.size.0,
                self.size.1,
                self.scale * 100.0
            ),
        ]
    }

    /// One of them by name, for a script: -1 for none.
    pub fn named(&self, name: &str) -> f64 {
        let v = match name {
            "frames" => return self.frames as f64,
            "missed" => return self.missed as f64,
            "wait_ms" => self.wait_ms,
            "cpu_ms" => self.cpu_ms,
            "gpu_ms" => self.gpu_ms.unwrap_or(-1.0),
            "scale" => self.scale,
            "hertz" => self.hertz,
            _ => -1.0,
        };
        v as f64
    }
}

/// How many pixels to draw, so a frame is ready for its refresh.
#[derive(Debug, Clone)]
pub struct Steps {
    at: usize,
    /// Smoothed
    cost: Option<f32>,
    /// Frames since the last step: the clock answers a few frames late, and
    /// a step makes the eyes' pictures again
    since: u32,
    /// Frames the next step up has looked affordable
    spare: u32,
    /// Each time a step up had to be taken back, the next waits longer
    patience: u32,
    rose: bool,
}

/// Each side's share of the eye's pixels: about a fifth of them a step.
pub const STEPS: [f32; 6] = [1.0, 0.9, 0.8, 0.72, 0.64, 0.57];
/// Over this share of a refresh the GPU has too much to draw...
const TOO_MUCH: f32 = 0.88;
/// ...and a step up must come to less than this one.
const ROOM: f32 = 0.75;

impl Default for Steps {
    fn default() -> Self {
        Self {
            at: 0,
            cost: None,
            since: 0,
            spare: 0,
            patience: 180,
            rose: false,
        }
    }
}

impl Steps {
    pub fn scale(&self) -> f32 {
        STEPS[self.at]
    }

    /// A frame's cost in milliseconds on the GPU (`None`: untimed, and then
    /// a missed refresh alone says it was too much), of `refresh` ms.
    pub fn frame(&mut self, gpu: Option<f32>, missed: bool, refresh: f32) -> f32 {
        self.since += 1;
        let share = match gpu {
            Some(ms) => ms / refresh.max(0.1),
            None if missed => 1.5,
            None => 0.5,
        };
        let cost = self.cost.map_or(share, |c| c + (share - c) * 0.15);
        self.cost = Some(cost);
        if self.since < 12 {
            return self.scale();
        }
        if cost > TOO_MUCH && self.at + 1 < STEPS.len() {
            self.at += 1;
            if std::mem::take(&mut self.rose) {
                self.patience = (self.patience * 2).min(3600);
            }
            self.cost = None;
            self.since = 0;
            self.spare = 0;
        } else if self.at > 0 {
            let up = STEPS[self.at - 1] / STEPS[self.at];
            self.spare = match cost * up * up < ROOM {
                true => self.spare + 1,
                false => 0,
            };
            if self.spare > self.patience {
                self.at -= 1;
                self.rose = true;
                self.cost = None;
                self.since = 0;
                self.spare = 0;
            }
        }
        self.scale()
    }
}

/// How long the GPU takes from one mark to another, a few frames late.
pub struct GpuClock {
    queries: wgpu::QuerySet,
    resolve: CountedBuffer,
    /// Read back in turn: a frame that finds none free goes untimed
    back: Vec<(CountedBuffer, Arc<AtomicU8>)>,
    ms_per_tick: f64,
    last: Option<f32>,
}

const FREE: u8 = 0;
const WAITING: u8 = 1;
const READY: u8 = 2;

impl GpuClock {
    /// `None` on a device without timestamps.
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue) -> Option<Self> {
        if !device.features().contains(wgpu::Features::TIMESTAMP_QUERY) {
            return None;
        }
        let buffer = |label, usage| {
            device.create_buffer_counted(&wgpu::BufferDescriptor {
                label: Some(label),
                size: 16,
                usage,
                mapped_at_creation: false,
            })
        };
        Some(Self {
            queries: device.create_query_set(&wgpu::QuerySetDescriptor {
                label: Some("VR Clock"),
                ty: wgpu::QueryType::Timestamp,
                count: 2,
            }),
            resolve: buffer(
                "VR Clock",
                wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC,
            ),
            back: (0..4)
                .map(|_| {
                    let usage = wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST;
                    (
                        buffer("VR Clock Read", usage),
                        Arc::new(AtomicU8::new(FREE)),
                    )
                })
                .collect(),
            ms_per_tick: queue.get_timestamp_period() as f64 / 1e6,
            last: None,
        })
    }

    /// Mark the time the GPU gets here: 0 the start, 1 the end.
    pub fn mark(&self, encoder: &mut wgpu::CommandEncoder, which: u32) {
        encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("VR Clock"),
            timestamp_writes: Some(wgpu::ComputePassTimestampWrites {
                query_set: &self.queries,
                beginning_of_pass_write_index: (which == 0).then_some(0),
                end_of_pass_write_index: (which == 1).then_some(1),
            }),
        });
    }

    /// After the end's mark, in the same encoder: which buffer it is read
    /// from, for [`asked`](Self::asked) once submitted.
    pub fn resolve(&self, encoder: &mut wgpu::CommandEncoder) -> Option<usize> {
        let free = |b: &(CountedBuffer, Arc<AtomicU8>)| b.1.load(Ordering::Acquire) == FREE;
        let i = self.back.iter().position(free)?;
        encoder.resolve_query_set(&self.queries, 0..2, &self.resolve, 0);
        encoder.copy_buffer_to_buffer(&self.resolve, 0, &self.back[i].0, 0, 16);
        Some(i)
    }

    pub fn asked(&self, which: Option<usize>) {
        let Some((buffer, state)) = which.and_then(|i| self.back.get(i)) else {
            return;
        };
        state.store(WAITING, Ordering::Release);
        let state = state.clone();
        buffer
            .slice(..)
            .map_async(wgpu::MapMode::Read, move |result| {
                let now = if result.is_ok() { READY } else { FREE };
                state.store(now, Ordering::Release);
            });
    }

    /// The last frame timed, in milliseconds.
    pub fn read(&mut self) -> Option<f32> {
        for (buffer, state) in &self.back {
            if state.load(Ordering::Acquire) != READY {
                continue;
            }
            if let Ok(bytes) = buffer.slice(..).get_mapped_range() {
                let tick = |at: usize| {
                    let mut raw = [0u8; 8];
                    raw.copy_from_slice(&bytes[at..at + 8]);
                    u64::from_le_bytes(raw)
                };
                let ticks = tick(8).saturating_sub(tick(0));
                // A clock that says nothing (#1316) is no clock
                self.last = (ticks > 0).then_some((ticks as f64 * self.ms_per_tick) as f32);
            }
            buffer.unmap();
            state.store(FREE, Ordering::Release);
        }
        self.last
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A GPU that takes `full` of a refresh at every pixel.
    fn run(steps: &mut Steps, full: f32, frames: u32) -> u32 {
        let mut changes = 0;
        for _ in 0..frames {
            let s = steps.scale();
            let ms = (0.1 + full * s * s) * 11.0;
            if steps.frame(Some(ms), ms > 11.0, 11.0) != s {
                changes += 1;
            }
        }
        changes
    }

    #[test]
    fn a_gpu_with_too_much_to_draw_is_given_less_and_settles() {
        let mut steps = Steps::default();
        assert_eq!(run(&mut steps, 0.5, 500), 0);
        run(&mut steps, 1.2, 600);
        let s = steps.scale();
        assert!(s < 0.9 && (0.1 + 1.2 * s * s) <= TOO_MUCH, "{s}");
        // It stays there: a picture that keeps changing size is seen
        assert!(run(&mut steps, 1.2, 2000) <= 2);
        // and comes back once there is less to draw
        run(&mut steps, 0.3, 8000);
        assert_eq!(steps.scale(), 1.0);
    }

    #[test]
    fn an_untimed_gpu_is_judged_by_what_it_misses() {
        let mut steps = Steps::default();
        for _ in 0..200 {
            steps.frame(None, true, 11.0);
        }
        assert!(steps.scale() < 0.8);
    }
}
