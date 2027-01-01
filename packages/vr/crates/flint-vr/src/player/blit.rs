//! One picture laid over part of another (`blit.wgsl`): everything between
//! the eyes as they are drawn and where they are seen.
//!
//! Nothing is made per frame: a source keeps its bind group ([`Source`]),
//! and a frame's lays share one uniform buffer, each at its own offset.

use flint_render::gpu_counts::{CountedBuffer, CountedDevice, CountedQueue};
use flint_render::TrustedShader;

/// A picture something is laid from.
pub struct Source {
    pub view: wgpu::TextureView,
    bind: wgpu::BindGroup,
}

/// What is laid where.
#[derive(Debug, Clone, Copy)]
pub struct Lay {
    /// The source's part: corner and size, 0 to 1 from the top left
    pub from: [f32; 4],
    /// The target's, the same way
    pub to: [f32; 4],
    /// How wide the edge fades, of the part
    pub fade: f32,
    /// The source is egui's: display values, where the target takes light
    pub hud: bool,
}

impl Default for Lay {
    fn default() -> Self {
        Self {
            from: [0.0, 0.0, 1.0, 1.0],
            to: [0.0, 0.0, 1.0, 1.0],
            fade: 0.0,
            hud: false,
        }
    }
}

/// The part of a picture of `from` pixels that fills `to` whole, its middle
/// kept: what a window shows of an eye.
pub fn cover(from: (u32, u32), to: (u32, u32)) -> [f32; 4] {
    let wide = |(w, h): (u32, u32)| w.max(1) as f32 / h.max(1) as f32;
    let (a, b) = (wide(from), wide(to));
    if b > a {
        let h = a / b;
        [0.0, (1.0 - h) / 2.0, 1.0, h]
    } else {
        let w = b / a;
        [(1.0 - w) / 2.0, 0.0, w, 1.0]
    }
}

/// How many lays a frame has: two eyes of two parts, the window's, the
/// HUD's two.
const LAYS: u64 = 8;
/// wgpu's default `min_uniform_buffer_offset_alignment`
const STRIDE: u64 = 256;

pub struct Blit {
    layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    module: wgpu::ShaderModule,
    pipeline_layout: wgpu::PipelineLayout,
    lays: CountedBuffer,
    lays_bind: wgpu::BindGroup,
    next: u64,
    /// One for each format and blend asked for
    pipelines: Vec<(wgpu::TextureFormat, bool, wgpu::RenderPipeline)>,
}

impl Blit {
    pub fn new(device: &wgpu::Device) -> Self {
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("VR Lay Source"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let lay_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("VR Lay"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: true,
                    min_binding_size: wgpu::BufferSize::new(48),
                },
                count: None,
            }],
        });
        let lays = device.create_buffer_counted(&wgpu::BufferDescriptor {
            label: Some("VR Lays"),
            size: LAYS * STRIDE,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let lays_bind = device.create_bind_group_counted(&wgpu::BindGroupDescriptor {
            label: Some("VR Lays"),
            layout: &lay_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &lays,
                    offset: 0,
                    size: wgpu::BufferSize::new(48),
                }),
            }],
        });
        Self {
            sampler: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("VR Lay"),
                mag_filter: wgpu::FilterMode::Linear,
                min_filter: wgpu::FilterMode::Linear,
                ..Default::default()
            }),
            module: device.create_trusted_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("VR Lay"),
                source: wgpu::ShaderSource::Wgsl(include_str!("blit.wgsl").into()),
            }),
            pipeline_layout: device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("VR Lay"),
                bind_group_layouts: &[Some(&layout), Some(&lay_layout)],
                immediate_size: 0,
            }),
            layout,
            lays,
            lays_bind,
            next: 0,
            pipelines: Vec::new(),
        }
    }

    /// A picture to lay from.
    pub fn source(&self, device: &wgpu::Device, view: wgpu::TextureView) -> Source {
        let bind = device.create_bind_group_counted(&wgpu::BindGroupDescriptor {
            label: Some("VR Lay Source"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
            ],
        });
        Source { view, bind }
    }

    /// The frame's lays begin again.
    pub fn new_frame(&mut self) {
        self.next = 0;
    }

    /// Make ready to lay into `format`, over what is there or in its place.
    fn prepare(&mut self, device: &wgpu::Device, format: wgpu::TextureFormat, over: bool) -> usize {
        let at = |p: &(wgpu::TextureFormat, bool, _)| p.0 == format && p.1 == over;
        if let Some(i) = self.pipelines.iter().position(at) {
            return i;
        }
        let pipeline = device.create_render_pipeline_counted(&wgpu::RenderPipelineDescriptor {
            label: Some("VR Lay"),
            layout: Some(&self.pipeline_layout),
            vertex: wgpu::VertexState {
                module: &self.module,
                entry_point: Some("vs_main"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleStrip,
                ..Default::default()
            },
            depth_stencil: None,
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &self.module,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format,
                    blend: over.then_some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });
        self.pipelines.push((format, over, pipeline));
        self.pipelines.len() - 1
    }

    /// Lay `source` into `target` (of `format`): `over` what is there, or
    /// in its place.
    #[allow(clippy::too_many_arguments)]
    pub fn lay(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        source: &Source,
        target: (&wgpu::TextureView, wgpu::TextureFormat),
        over: bool,
        lay: Lay,
    ) {
        let pipeline = self.prepare(device, target.1, over);
        let slot = self.next.min(LAYS - 1);
        self.next += 1;
        // The target's part in clip space, from its bottom left
        let [x, y, w, h] = lay.to;
        let values: [f32; 12] = [
            lay.from[0],
            lay.from[1],
            lay.from[2],
            lay.from[3],
            x * 2.0 - 1.0,
            1.0 - (y + h) * 2.0,
            w * 2.0,
            h * 2.0,
            lay.fade,
            lay.hud as u32 as f32,
            0.0,
            0.0,
        ];
        let mut bytes = [0u8; 48];
        for (to, v) in bytes.chunks_exact_mut(4).zip(values) {
            to.copy_from_slice(&v.to_ne_bytes());
        }
        queue.write_buffer_counted(&self.lays, slot * STRIDE, &bytes);
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("VR Lay"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target.0,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: if over {
                        wgpu::LoadOp::Load
                    } else {
                        wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT)
                    },
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        pass.set_pipeline(&self.pipelines[pipeline].2);
        pass.set_bind_group(0, &source.bind, &[]);
        pass.set_bind_group(1, &self.lays_bind, &[(slot * STRIDE) as u32]);
        pass.draw(0..4, 0..1);
    }
}

/// A picture to draw into and lay from.
pub fn picture(
    device: &wgpu::Device,
    label: &str,
    size: (u32, u32),
    format: wgpu::TextureFormat,
) -> wgpu::Texture {
    device.create_texture_counted(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: size.0.max(1),
            height: size.1.max(1),
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT
            | wgpu::TextureUsages::TEXTURE_BINDING
            | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_window_takes_an_eyes_middle() {
        assert_eq!(cover((1000, 1000), (1000, 1000)), [0.0, 0.0, 1.0, 1.0]);
        assert_eq!(cover((1000, 1000), (2000, 1000)), [0.0, 0.25, 1.0, 0.5]);
        assert_eq!(cover((1000, 1000), (500, 1000)), [0.25, 0.0, 0.5, 1.0]);
    }
}
