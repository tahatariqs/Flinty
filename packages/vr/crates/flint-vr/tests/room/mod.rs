//! A dark room with one bright card in it, seen in a headset: shared by the
//! simulated headset's tests and a real runtime's. Where the card lands in
//! an eye's picture is worked out here from the poses alone, with none of
//! the package's own camera in it, so a wrong eye, a wrong lens or a wrong
//! place shows.

#![allow(dead_code)] // each binary uses its own share
#![allow(clippy::disallowed_methods)] // the test's own targets and read-backs

use flint_ecs::FlintWorld;
use flint_import::ImportedMaterial;
use flint_package::headset::{HeadsetAsk, HeadsetDraw, HeadsetFrame, HeadsetGpu, HeadsetWindow};
use flint_package::{Headset, Resources};
use flint_physics::engine::prelude::*;
use flint_render::{Camera, DebugMode, FrameInputs, RendererConfig, SceneRenderer, Vertex};
use flint_runtime::InputState;
use flint_vr::player::state::VrState;

pub const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
pub const WINDOW: (u32, u32) = (640, 360);

pub struct Run {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub headset: Box<dyn Headset>,
    pub resources: Resources,
    pub input: InputState,
    pub renderer: SceneRenderer,
    pub world: FlintWorld,
    /// The scene's own camera, which the head rests at
    pub scene_camera: Camera,
    /// As the headset left it
    pub camera: Camera,
    pub window: wgpu::Texture,
    pub time: f64,
    pub quit: bool,
}

/// Open the headset `tables` asks for, as the player does.
pub fn open(
    tables: &str,
    scene: &std::path::Path,
) -> (anyhow::Result<Option<Box<dyn Headset>>>, Resources) {
    let mut resources = Resources::default();
    let tables: toml::Table = toml::from_str(tables).unwrap();
    let mut registry = flint_package::Registry::default();
    flint_package::Package::register(&flint_vr::player::PACKAGE, &mut registry);
    let point = registry
        .point::<flint_package::HeadsetPoint>()
        .expect("the package has a headset");
    let opened = (point.open)(&mut HeadsetAsk {
        resources: &mut resources,
        scene,
        tables: &tables,
        title: "Flint test",
    });
    (opened, resources)
}

/// A card facing +Z, `half` a side, its middle at `at`.
fn card(renderer: &mut SceneRenderer, device: &wgpu::Device, at: [f32; 3], half: f32) {
    let v = |x: f32, y: f32| Vertex {
        position: [at[0] + x * half, at[1] + y * half, at[2]],
        normal: [0.0, 0.0, 1.0],
        color: [1.0, 1.0, 1.0, 1.0],
        uv: [0.0, 0.0],
    };
    let corners = [v(-1.0, -1.0), v(1.0, -1.0), v(1.0, 1.0), v(-1.0, 1.0)];
    renderer.load_procedural_mesh(
        device,
        "card",
        &corners,
        &[0, 1, 2, 0, 2, 3, 0, 2, 1, 0, 3, 2],
        ImportedMaterial::vertex_colored("card"),
    );
}

pub fn run(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    mut headset: Box<dyn Headset>,
    resources: Resources,
    at: [f32; 3],
) -> Run {
    let mut renderer = SceneRenderer::new_headless(
        device,
        queue,
        FORMAT,
        WINDOW.0,
        WINDOW.1,
        RendererConfig::default(),
    );
    renderer.set_debug_mode(DebugMode::Unlit);
    renderer.set_clear_color([0.0, 0.0, 0.0, 1.0]);
    card(&mut renderer, device, at, 0.06);
    let mut world = FlintWorld::new();
    let id = world.spawn("card").unwrap();
    let here = toml::toml! { position = [0.0, 0.0, 0.0] };
    world.set_component(id, "transform", here.into()).unwrap();
    let model = toml::toml! { asset = "card" runtime = true };
    world.set_component(id, "model", model.into()).unwrap();
    headset
        .start(HeadsetGpu {
            device,
            queue,
            format: FORMAT,
        })
        .unwrap();
    let mut scene_camera = Camera::new();
    scene_camera.update_first_person(
        flint_core::Vec3::new(0.0, 1.65, 0.0),
        std::f32::consts::PI,
        0.0,
    );
    Run {
        device: device.clone(),
        queue: queue.clone(),
        headset,
        resources,
        input: InputState::new(),
        renderer,
        world,
        camera: scene_camera.clone(),
        scene_camera,
        window: device.create_texture(&wgpu::TextureDescriptor {
            label: None,
            size: wgpu::Extent3d {
                width: WINDOW.0,
                height: WINDOW.1,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        }),
        time: 0.0,
        quit: false,
    }
}

impl Run {
    fn gpu(&self) -> (wgpu::Device, wgpu::Queue) {
        (self.device.clone(), self.queue.clone())
    }

    /// One whole frame in the player's own order, the HUD a flat half-clear
    /// red. Whether the window was shown the headset's picture.
    pub fn frame(&mut self, step: Option<f64>) -> bool {
        let (device, queue) = self.gpu();
        let gpu = HeadsetGpu {
            device: &device,
            queue: &queue,
            format: FORMAT,
        };
        self.headset.begin_frame(&mut HeadsetFrame {
            input: &mut self.input,
            resources: &mut self.resources,
            time: self.time,
            frame_step: step,
            quit: &mut self.quit,
        });
        self.time += step.unwrap_or(1.0 / 90.0);
        self.camera = self.scene_camera.clone();
        self.headset
            .place_camera(&mut self.camera, &mut self.resources);
        self.renderer
            .prepare(&device, &queue, &self.world, &FrameInputs::default());
        self.headset.draw(&mut HeadsetDraw {
            gpu,
            renderer: &mut self.renderer,
            camera: &self.camera,
            world: &self.world,
            resources: &mut self.resources,
        });
        let view = self.window.create_view(&Default::default());
        let mut encoder = device.create_command_encoder(&Default::default());
        let shown = self.headset.window(&mut HeadsetWindow {
            gpu,
            encoder: &mut encoder,
            view: &view,
            size: WINDOW,
        });
        let panel = self.headset.hud_target(gpu, &mut encoder, WINDOW, FORMAT);
        if let Some(panel) = panel {
            drop(encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("HUD"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &panel,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Load,
                        store: wgpu::StoreOp::Store,
                    },
                })],
                ..Default::default()
            }));
            self.headset.hud_drawn(&mut encoder, &view);
        }
        queue.submit([encoder.finish()]);
        self.renderer.frame_submitted();
        self.headset.end_frame(gpu, &mut self.resources);
        self.input.end_frame();
        shown
    }

    pub fn state(&self) -> &VrState {
        self.resources.get::<VrState>().unwrap()
    }

    /// Where the card's middle is in each eye's picture, 0 to 1 from the
    /// top left, by the poses the frame was drawn from.
    pub fn expected(&self, card: [f32; 3]) -> [[f32; 2]; 2] {
        let state = self.state();
        let head = state.origin * state.head.pose;
        state.lenses.map(|lens| {
            let eye = head * lens.pose;
            let p = eye.inverse_transform_point(&Point::new(card[0], card[1], card[2]));
            let (x, y) = (p.x / -p.z, p.y / -p.z);
            let f = lens.fov;
            [
                (x - f.left) / (f.right - f.left),
                (f.up - y) / (f.up - f.down),
            ]
        })
    }
}

/// The pixels of a picture, four bytes each.
pub fn pixels(device: &wgpu::Device, queue: &wgpu::Queue, picture: &wgpu::Texture) -> Vec<u8> {
    let (w, h) = (picture.width(), picture.height());
    let row = (w * 4).div_ceil(256) * 256;
    let buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: (row * h) as u64,
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&Default::default());
    encoder.copy_texture_to_buffer(
        picture.as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &buffer,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(row),
                rows_per_image: None,
            },
        },
        wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
    );
    queue.submit([encoder.finish()]);
    buffer
        .slice(..)
        .map_async(wgpu::MapMode::Read, |r| r.unwrap());
    flint_render::wait_for_gpu(device).unwrap();
    let data = buffer.slice(..).get_mapped_range().unwrap();
    (0..h as usize)
        .flat_map(|y| data[y * row as usize..][..w as usize * 4].to_vec())
        .collect()
}

/// The middle of what is bright in a picture, 0 to 1 from the top left.
pub fn bright(device: &wgpu::Device, queue: &wgpu::Queue, picture: &wgpu::Texture) -> [f32; 2] {
    let w = picture.width() as usize;
    let (mut x, mut y, mut n) = (0.0f64, 0.0f64, 0.0f64);
    for (i, p) in pixels(device, queue, picture).chunks_exact(4).enumerate() {
        if p[1] > 128 {
            x += (i % w) as f64 + 0.5;
            y += (i / w) as f64 + 0.5;
            n += 1.0;
        }
    }
    assert!(n > 0.0, "nothing is bright in the picture");
    [
        (x / n / w as f64) as f32,
        (y / n / picture.height() as f64) as f32,
    ]
}
