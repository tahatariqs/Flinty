//! A view drawn again every frame into a picture its host owns: an eye of a
//! headset (ADR 0148). [`EyeView`] keeps what a view keeps at its own size
//! (a [`ViewSlot`](super::views::ViewSlot), as a comic panel's is) for as
//! long as its host draws it, so nothing is made again from frame to frame,
//! and the window's own frame before and after it is drawn as if it never
//! was.
//!
//! Two eyes are one look at one world, so the second may take three things
//! of the first's rather than make them again: the shadow maps (fitted by
//! [`EyeShadows::Fit`] to a camera that covers both), and the adapted
//! exposure. An exposure an eye would differ between the two, which no
//! display on a desk can show and a headset shows at once.
//!
//! What a lens does to a whole picture (a vignette, colour fringes, grain,
//! depth of field) is left out of an eye: it is laid about the picture's
//! centre, which is not where either eye looks, and the headset has lenses.

use super::views::ViewSlot;
use super::SceneRenderer;
use crate::camera::Camera;
use crate::gpu_counts::CountedDevice;
use crate::postprocess::PostProcessConfig;

/// One eye's view of the frame, kept by its host between frames.
#[derive(Default)]
pub struct EyeView {
    kept: Option<Kept>,
    made: u32,
}

struct Kept {
    fits: Fits,
    depth_view: wgpu::TextureView,
    slot: ViewSlot,
}

/// What a kept view was made for: another of any is another view.
#[derive(Clone, Copy, PartialEq)]
struct Fits {
    size: (u32, u32),
    msaa: u32,
    scale: f32,
    features: u64,
}

impl EyeView {
    pub fn new() -> Self {
        Self::default()
    }

    /// How often its targets were made, for tests: once, until its size,
    /// the render scale or the antialiasing changes.
    pub fn made(&self) -> u32 {
        self.made
    }
}

/// Which camera an eye's shadow maps are fitted to.
#[derive(Clone, Copy)]
pub enum EyeShadows<'a> {
    /// The eye's own.
    Own,
    /// This one, which sees all that the eyes drawn after it see: the next
    /// may [`Keep`](Self::Keep) the maps.
    Fit(&'a Camera),
    /// The maps as the last eye left them.
    Keep,
}

/// Where and how an eye is drawn.
pub struct EyeTarget<'a> {
    /// The picture, in the renderer's own format.
    pub view: &'a wgpu::TextureView,
    /// Its size in pixels.
    pub size: (u32, u32),
    /// How many of them the scene is drawn at, as `set_render_scale` has
    /// it for the window: 1 is all.
    pub scale: f32,
    pub camera: &'a Camera,
    pub shadows: EyeShadows<'a>,
    /// Time this view's passes, if the renderer times at all: one view of
    /// a frame may.
    pub timed: bool,
}

/// `config` without what belongs to a picture on a screen; see the module
/// docs.
fn for_an_eye(config: &PostProcessConfig) -> PostProcessConfig {
    PostProcessConfig {
        vignette_enabled: false,
        chromatic_aberration: 0.0,
        film_grain: 0.0,
        dof_strength: 0.0,
        ..config.clone()
    }
}

impl SceneRenderer {
    /// The format a frame is drawn in, which an [`EyeTarget`]'s view has.
    pub fn surface_format(&self) -> wgpu::TextureFormat {
        self.surface_format
    }

    /// The world as last read ([`prepare`](Self::prepare)), drawn for one
    /// eye into `target`. `first` is the eye drawn before it this frame,
    /// whose exposure it shares.
    ///
    /// The view's uniforms are written through the queue, so the caller
    /// submits `encoder` before it encodes another view or the window's
    /// frame: each eye is a submission of its own, as each panel of a comic
    /// page is. It calls [`frame_submitted`](Self::frame_submitted) once,
    /// for the whole frame.
    pub fn encode_eye(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        eye: &mut EyeView,
        first: Option<&mut EyeView>,
        target: &EyeTarget,
    ) {
        flint_core::scope!("encode_eye");
        if self.device_lost || target.size.0 == 0 || target.size.1 == 0 {
            return;
        }
        let fits = Fits {
            size: target.size,
            msaa: self.pipelines.samples(),
            scale: crate::clamp_render_scale(target.scale),
            features: self.views.features_epoch(),
        };
        let window_scale = std::mem::replace(&mut self.render_scale, fits.scale);
        if eye.kept.as_ref().is_none_or(|k| k.fits != fits) {
            eye.kept = Some(self.new_eye(device, fits));
            eye.made += 1;
        }
        let Some(kept) = eye.kept.as_mut() else {
            self.render_scale = window_scale;
            return;
        };
        let mut first = first.and_then(|f| f.kept.as_mut());
        if let Some(first) = first.as_deref_mut() {
            kept.slot.trade_exposure(&mut first.slot);
        }

        let config = for_an_eye(&self.postprocess_config);
        let config = std::mem::replace(&mut self.postprocess_config, config);
        self.swap_view(&mut kept.slot);
        // The window's: its timer's scopes, its description, its captures
        let timer = match target.timed {
            true => None,
            false => self.gpu_timer.take(),
        };
        let log = self.frame_log.take();
        let taps = self.frame_taps.take();
        self.eye = super::EyeDraw {
            keep_shadows: matches!(target.shadows, EyeShadows::Keep),
            shadow_camera: match target.shadows {
                EyeShadows::Fit(camera) => Some(camera.clone()),
                _ => None,
            },
            hold_exposure: first.is_some(),
        };

        self.encode_to(
            device,
            queue,
            encoder,
            crate::bind_cache::DepthTarget::new(&kept.depth_view),
            target.camera,
            target.view,
        );

        self.eye = Default::default();
        self.frame_taps = taps;
        self.frame_log = log;
        if timer.is_some() {
            self.gpu_timer = timer;
        }
        self.swap_view(&mut kept.slot);
        self.render_scale = window_scale;
        self.postprocess_config = config;
        if let Some(first) = first {
            kept.slot.trade_exposure(&mut first.slot);
        }
    }

    fn new_eye(&mut self, device: &wgpu::Device, fits: Fits) -> Kept {
        let (width, height) = fits.size;
        let depth = device.create_texture_counted(&wgpu::TextureDescriptor {
            label: Some("Eye Depth"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let mut slot = self.new_slot();
        self.swap_view(&mut slot);
        self.resize_postprocess(device, width, height);
        self.swap_view(&mut slot);
        Kept {
            fits,
            depth_view: depth.create_view(&wgpu::TextureViewDescriptor::default()),
            slot,
        }
    }
}
