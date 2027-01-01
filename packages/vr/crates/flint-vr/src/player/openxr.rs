//! A real headset, through OpenXR: SteamVR's runtime on a PC and on a Steam
//! Frame, or any other (Monado's is what this is tested against). OpenXRS
//! (the `openxr` crate) is the whole of the binding; nothing of OpenXR's is
//! declared here.
//!
//! The loader (`openxr_loader`) is looked for when a run asks for a headset
//! and never before. A game ships it beside its program on Windows, where no
//! system has it; a Linux system's package has it, and so does Steam's.

use super::runtime::{Panel, Room, Runtime, Screen, Turn};
use super::state::{Buzz, Fov, HandState, Lens, Pose, Tracked};
use super::vulkan::{self, Raw};
use crate::profiles::{Act, Kind, Profile, HANDS, PROFILES};
use ::openxr as xr;
use anyhow::{anyhow, Context, Result};
use flint_package::headset::HeadsetGpu;
use flint_physics::engine::prelude::*;
use flint_render::GpuParts;

/// An OpenXR error, and what was being done.
pub trait XrResult<T> {
    fn said(self, what: &str) -> Result<T>;
}

impl<T> XrResult<T> for xr::Result<T> {
    fn said(self, what: &str) -> Result<T> {
        self.map_err(|e| anyhow!("{what}: {e}"))
    }
}

const VIEWS: xr::ViewConfigurationType = xr::ViewConfigurationType::PRIMARY_STEREO;
/// Where the floor is under a headset that only knows where it began.
const SEATED_EYES: f32 = 1.3;

/// One act's action, by what it gives.
enum Action {
    Pose(xr::Action<xr::Posef>),
    Haptic(xr::Action<xr::Haptic>),
    Value(xr::Action<f32>),
    Axes(xr::Action<xr::Vector2f>),
    Button(xr::Action<bool>),
}

/// A swapchain, and its images as wgpu's.
struct Chain {
    chain: xr::Swapchain<xr::Vulkan>,
    size: (u32, u32),
    textures: Vec<wgpu::Texture>,
    /// Each image's layers
    views: Vec<Vec<wgpu::TextureView>>,
    /// The image that is ours until it is released
    held: Option<usize>,
}

/// What lives from the device to the run's end. The order is the order it
/// goes in: the pictures, then the spaces, then the session.
struct Live {
    eyes: Chain,
    hud: Option<Chain>,
    room: xr::Space,
    head: xr::Space,
    /// Each hand's grip and aim
    hands: [[xr::Space; 2]; 2],
    frames: xr::FrameStream<xr::Vulkan>,
    waiter: xr::FrameWaiter,
    session: xr::Session<xr::Vulkan>,
    device: wgpu::Device,
    format: wgpu::TextureFormat,
    vk_format: u32,
}

/// The frame begun and not ended.
#[derive(Clone, Copy)]
struct Open {
    at: xr::Time,
    /// The eyes as the picture was drawn from them
    eyes: Option<[xr::View; 2]>,
}

pub struct OpenXr {
    live: Option<Live>,
    raw: Option<Raw>,
    set: xr::ActionSet,
    actions: Vec<(Act, Action)>,
    paths: [xr::Path; 2],
    system: xr::SystemId,
    name: String,
    running: bool,
    focused: bool,
    open: Option<Open>,
    last: Option<xr::Time>,
    controllers: [&'static str; 2],
    /// Said once: a runtime that refuses a call refuses it every frame
    warned: bool,
    instance: xr::Instance,
}

fn pose(p: &xr::Posef) -> Option<Pose> {
    let (q, v) = (p.orientation, p.position);
    let length = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
    let sound = [v.x, v.y, v.z].iter().all(|c| c.is_finite());
    ((length - 1.0).abs() < 0.1 && sound).then(|| {
        Pose::from_parts(
            Translation::new(v.x, v.y, v.z),
            Rotation::new_normalize(nalgebra::Quaternion::new(q.w, q.x, q.y, q.z)),
        )
    })
}

fn posef(p: &Pose) -> xr::Posef {
    let (q, v) = (p.rotation.coords, p.translation.vector);
    xr::Posef {
        orientation: xr::Quaternionf {
            x: q.x,
            y: q.y,
            z: q.z,
            w: q.w,
        },
        position: xr::Vector3f {
            x: v.x,
            y: v.y,
            z: v.z,
        },
    }
}

fn lens(view: &xr::View) -> Option<Lens> {
    let fov = Fov {
        left: view.fov.angle_left.tan(),
        right: view.fov.angle_right.tan(),
        up: view.fov.angle_up.tan(),
        down: view.fov.angle_down.tan(),
    };
    let sound = fov.right - fov.left > 0.01 && fov.up - fov.down > 0.01;
    Some(Lens {
        pose: pose(&view.pose)?,
        fov,
    })
    .filter(|_| sound)
}

/// Every extension asked for that the runtime offers: the profiles', and
/// the few others used.
fn wanted(has: &xr::ExtensionSet) -> xr::ExtensionSet {
    let mut ask = xr::ExtensionSet::default();
    ask.khr_vulkan_enable2 = has.khr_vulkan_enable2;
    ask.ext_local_floor = has.ext_local_floor;
    ask.fb_display_refresh_rate = has.fb_display_refresh_rate;
    // The controllers', by whether OpenXRS knows their name yet
    ask.meta_touch_controller_plus = has.meta_touch_controller_plus;
    ask.fb_touch_controller_pro = has.fb_touch_controller_pro;
    ask.bd_controller_interaction = has.bd_controller_interaction;
    ask.bd_ultra_controller_interaction = has.bd_ultra_controller_interaction;
    ask.khr_generic_controller = has.khr_generic_controller;
    ask.other = has
        .other
        .iter()
        .filter(|name| {
            PROFILES
                .iter()
                .any(|p| p.extension.is_some_and(|e| is(name, e)))
        })
        .cloned()
        .collect();
    ask
}

/// Whether an extension's name, as OpenXR gives it (ending in a nul), is
/// this one.
fn is(name: &[u8], this: &str) -> bool {
    name.strip_suffix(&[0]).unwrap_or(name) == this.as_bytes()
}

impl OpenXr {
    /// Ask for the headset. Nothing is drawn with yet.
    pub fn open(title: &str) -> Result<Self> {
        // SAFETY: the loader the system or the game has, which is OpenXR's
        // own; it stays loaded for as long as anything made through it.
        let entry = unsafe { xr::Entry::load(&()) }.map_err(|e| {
            anyhow!(
                "no OpenXR loader ({e}): on Windows put Khronos' openxr_loader.dll beside the \
                 game, on Linux install libopenxr-loader1"
            )
        })?;
        let has = entry
            .enumerate_extensions()
            .said("no OpenXR runtime answers: is SteamVR installed, and set as OpenXR's?")?;
        if !has.khr_vulkan_enable2 {
            anyhow::bail!("the OpenXR runtime doesn't take Vulkan pictures");
        }
        let ask = wanted(&has);
        // Names have a limit to OpenXR, in bytes
        let title: String = match title.is_empty() {
            true => "Flint".to_string(),
            false => title.chars().filter(|c| c.is_ascii()).take(100).collect(),
        };
        let instance = entry
            .create_instance(
                &xr::ApplicationInfo {
                    application_name: &title,
                    application_version: 1,
                    engine_name: "Flint",
                    engine_version: 1,
                    // What is used is all 1.0's, and a runtime may have no
                    // more
                    api_version: xr::Version::new(1, 0, 0),
                },
                &ask,
                &[],
                &(),
            )
            .said("the OpenXR runtime didn't start")?;
        let about = instance.properties().said("the OpenXR runtime")?;
        let system = instance
            .system(xr::FormFactor::HEAD_MOUNTED_DISPLAY)
            .said("no headset is connected")?;
        let headset = instance
            .system_properties(system)
            .map_or_else(|_| "a headset".to_string(), |p| p.system_name);
        let (set, actions) = make_actions(&instance)?;
        suggest(&instance, &ask, &actions)?;
        let path = |hand: &str| instance.string_to_path(hand).said("a hand");
        Ok(Self {
            live: None,
            raw: None,
            set,
            actions,
            paths: [path(HANDS[0])?, path(HANDS[1])?],
            system,
            name: format!(
                "{headset} ({} {})",
                about.runtime_name, about.runtime_version
            ),
            running: false,
            focused: false,
            open: None,
            last: None,
            controllers: ["", ""],
            warned: false,
            instance,
        })
    }

    /// A call that failed inside a frame: said once, the frame goes on.
    fn grumble(&mut self, what: &str, e: impl std::fmt::Display) {
        if !std::mem::replace(&mut self.warned, true) {
            tracing::warn!("headset: {what}: {e}");
        }
    }

    fn action(&self, act: Act) -> Option<&Action> {
        self.actions.iter().find(|a| a.0 == act).map(|a| &a.1)
    }

    /// Hear what the runtime has to say. True when the run is to end.
    fn listen(&mut self, turn: &mut Turn) {
        let mut storage = xr::EventDataBuffer::new();
        let mut look = false;
        loop {
            let event = match self.instance.poll_event(&mut storage) {
                Ok(Some(event)) => event,
                Ok(None) => break,
                Err(e) => {
                    self.grumble("its events", e);
                    break;
                }
            };
            use xr::Event as E;
            match event {
                E::SessionStateChanged(change) => {
                    let Some(live) = &self.live else { continue };
                    let state = change.state();
                    self.focused = state == xr::SessionState::FOCUSED;
                    let done = match state {
                        xr::SessionState::READY => {
                            self.running = true;
                            live.session.begin(VIEWS).map(|_| ())
                        }
                        xr::SessionState::STOPPING => {
                            self.running = false;
                            live.session.end().map(|_| ())
                        }
                        xr::SessionState::EXITING | xr::SessionState::LOSS_PENDING => {
                            self.running = false;
                            turn.quit = true;
                            Ok(())
                        }
                        xr::SessionState::FOCUSED => {
                            look = true;
                            Ok(())
                        }
                        _ => Ok(()),
                    };
                    if let Err(e) = done {
                        self.running = false;
                        self.grumble("its session", e);
                    }
                }
                E::InstanceLossPending(_) => turn.quit = true,
                E::InteractionProfileChanged(_) => look = true,
                E::ReferenceSpaceChangePending(change) => {
                    turn.recentered |=
                        change.reference_space_type() != xr::ReferenceSpaceType::VIEW;
                }
                _ => {}
            }
        }
        if look {
            for i in 0..2 {
                self.controllers[i] = self.controller(self.paths[i]);
            }
        }
    }

    /// What the player holds in a hand.
    fn controller(&self, hand: xr::Path) -> &'static str {
        let Some(live) = &self.live else { return "" };
        let Ok(path) = live.session.current_interaction_profile(hand) else {
            return "";
        };
        if path == xr::Path::NULL {
            return "";
        }
        match self.instance.path_to_string(path) {
            Ok(path) => Profile::of_path(&path).map_or("An unknown controller", |p| p.name),
            Err(_) => "",
        }
    }

    /// Where the head and the eyes are at `at`.
    fn look(&mut self, at: xr::Time, room: &mut Room) -> Option<[xr::View; 2]> {
        let live = self.live.as_ref()?;
        match live.head.relate(&live.room, at) {
            Ok((place, speed)) => room.head = tracked(&place, &speed, &room.head),
            Err(e) => {
                self.grumble("where the head is", e);
                return None;
            }
        }
        let (flags, views) = match live.session.locate_views(VIEWS, at, &live.room) {
            Ok(views) => views,
            Err(e) => {
                self.grumble("where the eyes are", e);
                return None;
            }
        };
        let valid = xr::ViewStateFlags::ORIENTATION_VALID | xr::ViewStateFlags::POSITION_VALID;
        let views: [xr::View; 2] = views.try_into().ok()?;
        let lenses = [lens(&views[0])?, lens(&views[1])?];
        if !flags.contains(valid) {
            return None;
        }
        room.eyes = Some(lenses);
        Some(views)
    }

    fn hands(&mut self, at: xr::Time, room: &mut Room) {
        let Some(live) = &self.live else { return };
        if let Err(e) = live
            .session
            .sync_actions(&[xr::ActiveActionSet::new(&self.set)])
        {
            self.grumble("its controllers", e);
            return;
        }
        for i in 0..2 {
            let hand: &mut HandState = &mut room.hands[i];
            for (space, kept) in live.hands[i].iter().zip([&mut hand.grip, &mut hand.aim]) {
                if let Ok((place, speed)) = space.relate(&live.room, at) {
                    *kept = tracked(&place, &speed, kept);
                }
            }
            hand.controller = self.controllers[i];
            let value = |act| match self.action(act) {
                Some(Action::Value(a)) => a
                    .state(&live.session, self.paths[i])
                    .ok()
                    .filter(|s| s.is_active)
                    .map_or(0.0, |s| s.current_state.clamp(0.0, 1.0)),
                _ => 0.0,
            };
            let axes = |act| match self.action(act) {
                Some(Action::Axes(a)) => a
                    .state(&live.session, self.paths[i])
                    .ok()
                    .filter(|s| s.is_active)
                    .map_or([0.0; 2], |s| [s.current_state.x, s.current_state.y]),
                _ => [0.0; 2],
            };
            hand.trigger = value(Act::Trigger);
            hand.squeeze = value(Act::Squeeze);
            hand.stick = axes(Act::Stick);
            hand.pad = axes(Act::Pad);
            let held: Vec<Act> = self
                .actions
                .iter()
                .filter_map(|(act, action)| match action {
                    Action::Button(a) => {
                        let s = a.state(&live.session, self.paths[i]).ok()?;
                        (s.is_active && s.current_state).then_some(*act)
                    }
                    _ => None,
                })
                .collect();
            hand.set_buttons(held);
        }
    }
}

/// What a space says, over where it was when it says nothing.
fn tracked(place: &xr::SpaceLocation, speed: &xr::SpaceVelocity, was: &Tracked) -> Tracked {
    use xr::{SpaceLocationFlags as At, SpaceVelocityFlags as Fast};
    let valid = At::ORIENTATION_VALID | At::POSITION_VALID;
    let Some(pose) = pose(&place.pose).filter(|_| place.location_flags.contains(valid)) else {
        return Tracked {
            pose: was.pose,
            ..Default::default()
        };
    };
    let speed_of = |v: xr::Vector3f, flag| match speed.velocity_flags.contains(flag) {
        true => vector![v.x, v.y, v.z],
        false => Vector::zeros(),
    };
    Tracked {
        pose,
        velocity: speed_of(speed.linear_velocity, Fast::LINEAR_VALID),
        spin: speed_of(speed.angular_velocity, Fast::ANGULAR_VALID),
        seen: true,
    }
}

/// An action for each act, for either hand.
fn make_actions(instance: &xr::Instance) -> Result<(xr::ActionSet, Vec<(Act, Action)>)> {
    let set = instance
        .create_action_set("play", "Play", 0)
        .said("the controls")?;
    let hands = [
        instance.string_to_path(HANDS[0]).said("the left hand")?,
        instance.string_to_path(HANDS[1]).said("the right hand")?,
    ];
    let mut actions = Vec::new();
    for act in Act::ALL {
        let name = act.name();
        // What the runtime's own binding screen calls it
        let shown = name.replace('_', " ");
        let made = match act.kind() {
            Kind::Pose => set.create_action(name, &shown, &hands).map(Action::Pose),
            Kind::Haptic => set.create_action(name, &shown, &hands).map(Action::Haptic),
            Kind::Value => set.create_action(name, &shown, &hands).map(Action::Value),
            Kind::Axes => set.create_action(name, &shown, &hands).map(Action::Axes),
            Kind::Button => set.create_action(name, &shown, &hands).map(Action::Button),
        };
        actions.push((act, made.said(name)?));
    }
    Ok((set, actions))
}

/// Tell the runtime where each act is on every controller it may have.
fn suggest(
    instance: &xr::Instance,
    asked: &xr::ExtensionSet,
    actions: &[(Act, Action)],
) -> Result<()> {
    let names = asked.names();
    let mut taken = 0;
    for profile in PROFILES {
        if let Some(extension) = profile.extension {
            if !names.iter().any(|n| is(n, extension)) {
                continue;
            }
        }
        let mut bindings = Vec::new();
        for (act, path) in profile.bindings() {
            let path = instance.string_to_path(&path).said(&path)?;
            let Some((_, action)) = actions.iter().find(|a| a.0 == act) else {
                continue;
            };
            bindings.push(match action {
                Action::Pose(a) => xr::Binding::new(a, path),
                Action::Haptic(a) => xr::Binding::new(a, path),
                Action::Value(a) => xr::Binding::new(a, path),
                Action::Axes(a) => xr::Binding::new(a, path),
                Action::Button(a) => xr::Binding::new(a, path),
            });
        }
        let at = instance
            .string_to_path(&profile.full_path())
            .said(profile.name)?;
        // One controller refused is one controller less
        match instance.suggest_interaction_profile_bindings(at, &bindings) {
            Ok(()) => taken += 1,
            Err(e) => tracing::warn!("headset: the {}'s buttons: {e}", profile.name),
        }
    }
    if taken == 0 {
        anyhow::bail!("the OpenXR runtime took no controller's buttons");
    }
    Ok(())
}

impl Chain {
    fn new(
        session: &xr::Session<xr::Vulkan>,
        device: &wgpu::Device,
        size: (u32, u32),
        layers: u32,
        format: (wgpu::TextureFormat, u32),
    ) -> Result<Self> {
        use xr::SwapchainUsageFlags as Use;
        let chain = session
            .create_swapchain(&xr::SwapchainCreateInfo {
                create_flags: xr::SwapchainCreateFlags::EMPTY,
                usage_flags: Use::COLOR_ATTACHMENT | Use::SAMPLED | Use::TRANSFER_SRC,
                format: format.1,
                sample_count: 1,
                width: size.0,
                height: size.1,
                face_count: 1,
                array_size: layers,
                mip_count: 1,
            })
            .said("the headset's pictures")?;
        let images = chain.enumerate_images().said("the headset's pictures")?;
        let mut textures = Vec::new();
        for image in images {
            // SAFETY: an image of the swapchain just made on this device,
            // as it was asked for; `Chain` drops its textures with the
            // swapchain, after the device has been waited for.
            textures.push(unsafe { vulkan::texture(device, image, format.0, size, layers)? });
        }
        let views = textures
            .iter()
            .map(|t| {
                (0..layers)
                    .map(|layer| {
                        t.create_view(&wgpu::TextureViewDescriptor {
                            label: Some("Headset Image"),
                            dimension: Some(wgpu::TextureViewDimension::D2),
                            base_array_layer: layer,
                            array_layer_count: Some(1),
                            ..Default::default()
                        })
                    })
                    .collect()
            })
            .collect();
        Ok(Self {
            chain,
            size,
            textures,
            views,
            held: None,
        })
    }

    /// The next image, waited for until the compositor lets it go.
    fn acquire(&mut self) -> xr::Result<usize> {
        if let Some(held) = self.held {
            return Ok(held);
        }
        let image = self.chain.acquire_image()? as usize;
        self.chain.wait_image(xr::Duration::INFINITE)?;
        self.held = Some(image);
        Ok(image)
    }

    /// Hand the image back. Its drawing is submitted, and it is in the
    /// layout it was lent in ([`give_back`]).
    fn release(&mut self) -> xr::Result<bool> {
        match self.held.take() {
            Some(_) => self.chain.release_image().map(|()| true),
            None => Ok(false),
        }
    }

    fn part(&self, layer: u32) -> xr::SwapchainSubImage<'_, xr::Vulkan> {
        xr::SwapchainSubImage::new()
            .swapchain(&self.chain)
            .image_array_index(layer)
            .image_rect(xr::Rect2Di {
                offset: xr::Offset2Di { x: 0, y: 0 },
                extent: xr::Extent2Di {
                    width: self.size.0 as i32,
                    height: self.size.1 as i32,
                },
            })
    }
}

/// Put the images held back in the layout the runtime lends them in: the
/// window may have read one since.
fn give_back<'a>(gpu: HeadsetGpu, chains: impl Iterator<Item = &'a Chain>) {
    let held: Vec<&wgpu::Texture> = chains.filter_map(|c| c.textures.get(c.held?)).collect();
    if held.is_empty() {
        return;
    }
    let mut encoder = gpu
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("Headset Images Back"),
        });
    encoder.transition_resources(
        std::iter::empty(),
        held.into_iter().map(|texture| wgpu::TextureTransition {
            texture,
            selector: None,
            state: wgpu::TextureUses::COLOR_TARGET,
        }),
    );
    gpu.queue.submit([encoder.finish()]);
}

impl Runtime for OpenXr {
    fn name(&self) -> String {
        self.name.clone()
    }

    fn gpu(&mut self) -> Result<Option<GpuParts>> {
        let (parts, raw) = vulkan::open(&self.instance, self.system)?;
        self.raw = Some(raw);
        Ok(Some(parts))
    }

    fn start(&mut self, gpu: HeadsetGpu, scale: f32, hertz: f32) -> Result<Screen> {
        let raw = self.raw.context("the headset's GPU isn't open")?;
        // SAFETY: the instance and the device are the ones the runtime made
        // (`vulkan::open`), and outlive the session: `finish` ends it
        // before the player lets its device go.
        let (session, waiter, frames) = unsafe {
            self.instance
                .create_session::<xr::Vulkan>(self.system, &raw.session())
        }
        .said("the headset's session")?;
        session
            .attach_action_sets(&[&self.set])
            .said("the controls")?;

        let spaces = session.enumerate_reference_spaces().said("the room")?;
        let same = xr::Posef::IDENTITY;
        let below = xr::Posef {
            position: xr::Vector3f {
                x: 0.0,
                y: -SEATED_EYES,
                z: 0.0,
            },
            ..same
        };
        use xr::ReferenceSpaceType as Space;
        let (kind, from) = match &spaces {
            s if s.contains(&Space::STAGE) => (Space::STAGE, same),
            s if s.contains(&Space::LOCAL_FLOOR) => (Space::LOCAL_FLOOR, same),
            _ => (Space::LOCAL, below),
        };
        let room = session
            .create_reference_space(kind, from)
            .said("the room")?;
        let head = session
            .create_reference_space(Space::VIEW, same)
            .said("the head")?;
        let hand = |path| -> Result<[xr::Space; 2]> {
            let space = |act| match self.action(act) {
                Some(Action::Pose(a)) => a.create_space(&session, path, same).said("a hand"),
                _ => Err(anyhow!("a hand has no action")),
            };
            Ok([space(Act::Grip)?, space(Act::Aim)?])
        };
        let hands = [hand(self.paths[0])?, hand(self.paths[1])?];

        if hertz > 0.0 && self.instance.exts().fb_display_refresh_rate.is_some() {
            let rates = session
                .enumerate_display_refresh_rates()
                .unwrap_or_default();
            let near = rates
                .into_iter()
                .min_by(|a, b| (a - hertz).abs().total_cmp(&(b - hertz).abs()));
            if let Some(rate) = near {
                if let Err(e) = session.request_display_refresh_rate(rate) {
                    tracing::warn!("headset: {rate} Hz: {e}");
                }
            }
        }

        // The format the renderer draws in if the headset takes it: each eye
        // is then drawn straight into the headset's picture
        let has = session
            .enumerate_swapchain_formats()
            .said("the headset's formats")?;
        let (format, vk_format) = [
            gpu.format,
            wgpu::TextureFormat::Bgra8UnormSrgb,
            wgpu::TextureFormat::Rgba8UnormSrgb,
        ]
        .into_iter()
        .filter_map(|f| Some((f, vulkan::format_of(f)?)))
        .find(|(_, vk)| has.contains(vk))
        .context("the headset takes no picture of 8 bits a colour")?;

        let views = self
            .instance
            .enumerate_view_configuration_views(self.system, VIEWS)
            .said("the headset's eyes")?;
        let eye = views.first().context("the headset has no eyes")?;
        let side = |asked: u32, most: u32| {
            // Even: the targets beside it are halved
            (((asked as f32 * scale / 2.0).round() as u32) * 2).clamp(64, most.max(64))
        };
        let most = gpu.device.limits().max_texture_dimension_2d;
        let size = (
            side(
                eye.recommended_image_rect_width,
                eye.max_image_rect_width.min(most),
            ),
            side(
                eye.recommended_image_rect_height,
                eye.max_image_rect_height.min(most),
            ),
        );
        let eyes = Chain::new(&session, gpu.device, size, 2, (format, vk_format))?;
        let pictures = eyes
            .views
            .iter()
            .map(|v| [v[0].clone(), v[1].clone()])
            .collect();
        self.live = Some(Live {
            eyes,
            hud: None,
            room,
            head,
            hands,
            frames,
            waiter,
            session,
            device: gpu.device.clone(),
            format,
            vk_format,
        });
        Ok(Screen {
            size,
            format,
            pictures,
        })
    }

    fn begin(&mut self, _time: f64, _stepped: bool, room: &mut Room) -> Turn {
        let mut turn = Turn::default();
        self.listen(&mut turn);
        if !self.running || self.open.is_some() {
            // Nothing paces the run while the headset is off a head: leave
            // the processor to others
            if !turn.quit {
                std::thread::sleep(std::time::Duration::from_millis(8));
            }
            return turn;
        }
        let Some(live) = &mut self.live else {
            return turn;
        };
        let state = match live.waiter.wait() {
            Ok(state) => state,
            Err(e) => {
                self.grumble("its turn", e);
                return turn;
            }
        };
        if let Err(e) = live.frames.begin() {
            self.grumble("its frame", e);
            return turn;
        }
        let at = state.predicted_display_time;
        self.open = Some(Open { at, eyes: None });
        let period = state.predicted_display_period.as_nanos() as f64 / 1e9;
        turn.period = Some(period).filter(|p| (0.001..0.1).contains(p));
        turn.since = self
            .last
            .map_or(0.0, |last| (at.as_nanos() - last.as_nanos()) as f64 / 1e9);
        self.last = Some(at);
        turn.focused = self.focused;
        let eyes = self.look(at, room);
        turn.shown = state.should_render && eyes.is_some();
        self.hands(at, room);
        turn
    }

    fn late(&mut self, room: &mut Room) {
        let Some(mut open) = self.open else { return };
        if let Some(eyes) = self.look(open.at, room) {
            open.eyes = Some(eyes);
            self.open = Some(open);
        }
    }

    fn picture(&mut self) -> Option<usize> {
        // Only with eyes to say where it was drawn from
        self.open?.eyes?;
        match self.live.as_mut()?.eyes.acquire() {
            Ok(image) => Some(image),
            Err(e) => {
                self.grumble("its picture", e);
                None
            }
        }
    }

    fn hud(&mut self, gpu: HeadsetGpu, size: (u32, u32)) -> Option<&wgpu::TextureView> {
        self.open?;
        let live = self.live.as_mut()?;
        let size = (size.0.max(1), size.1.max(1));
        let got = (|| -> Result<usize> {
            if live.hud.as_ref().is_none_or(|h| h.size != size) {
                // The last one's pictures may still be read
                if live.hud.is_some() {
                    flint_render::wait_for_gpu(&live.device)?;
                }
                live.hud = None;
                let format = (live.format, live.vk_format);
                live.hud = Some(Chain::new(&live.session, gpu.device, size, 1, format)?);
            }
            let hud = live.hud.as_mut().context("the HUD's picture")?;
            hud.acquire().said("the HUD's picture")
        })();
        match got {
            Ok(image) => self.live.as_ref()?.hud.as_ref()?.views[image].first(),
            Err(e) => {
                self.grumble("the HUD", e);
                None
            }
        }
    }

    fn buzz(&mut self, buzz: &Buzz) {
        let (Some(live), Some(Action::Haptic(action))) = (&self.live, self.action(Act::Haptic))
        else {
            return;
        };
        if !self.focused {
            return;
        }
        let event = xr::HapticVibration::new()
            .amplitude(buzz.strength.clamp(0.0, 1.0))
            .frequency(match buzz.hertz > 0.0 {
                true => buzz.hertz,
                false => xr::FREQUENCY_UNSPECIFIED,
            })
            .duration(xr::Duration::from_nanos(
                (buzz.seconds.clamp(0.0, 10.0) as f64 * 1e9) as i64,
            ));
        let hand = self.paths[buzz.side as usize];
        if let Err(e) = action.apply_feedback(&live.session, hand, &event) {
            self.grumble("a buzz", e);
        }
    }

    fn end(&mut self, gpu: HeadsetGpu, panel: Option<Panel>) {
        let Some(open) = self.open.take() else { return };
        let Some(live) = &mut self.live else { return };
        give_back(gpu, std::iter::once(&live.eyes).chain(&live.hud));
        let eyes = live.eyes.release().unwrap_or(false);
        let hud = match &mut live.hud {
            Some(hud) => hud.release().unwrap_or(false),
            None => false,
        };
        let views = open.eyes.filter(|_| eyes).map(|eyes| {
            [0, 1].map(|i| {
                xr::CompositionLayerProjectionView::new()
                    .pose(eyes[i].pose)
                    .fov(eyes[i].fov)
                    .sub_image(live.eyes.part(i as u32))
            })
        });
        let scene = views.as_ref().map(|views| {
            xr::CompositionLayerProjection::new()
                .space(&live.room)
                .views(views)
        });
        let quad = match (&live.hud, panel) {
            (Some(chain), Some(panel)) if hud => Some(
                xr::CompositionLayerQuad::new()
                    .layer_flags(xr::CompositionLayerFlags::BLEND_TEXTURE_SOURCE_ALPHA)
                    .space(&live.room)
                    .eye_visibility(xr::EyeVisibility::BOTH)
                    .sub_image(chain.part(0))
                    .pose(posef(&panel.pose))
                    .size(xr::Extent2Df {
                        width: panel.size[0],
                        height: panel.size[1],
                    }),
            ),
            _ => None,
        };
        let mut layers: Vec<&xr::CompositionLayerBase<xr::Vulkan>> = Vec::new();
        if let Some(scene) = &scene {
            layers.push(scene);
        }
        if let Some(quad) = &quad {
            layers.push(quad);
        }
        let done = live
            .frames
            .end(open.at, xr::EnvironmentBlendMode::OPAQUE, &layers);
        if let Err(e) = done {
            self.grumble("its frame", e);
        }
    }

    fn finish(&mut self) {
        self.open = None;
        self.running = false;
        if let Some(live) = self.live.take() {
            // Nothing of the headset's may be in use when it goes
            if let Err(e) = flint_render::wait_for_gpu(&live.device) {
                tracing::warn!("headset: the GPU, at the end: {e}");
            }
        }
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pose_goes_over_and_back() {
        let p = Pose::new(vector![1.0, -2.0, 3.0], vector![0.3, 0.9, -0.2]);
        let back = pose(&posef(&p)).unwrap();
        assert!((back.translation.vector - p.translation.vector).norm() < 1e-6);
        assert!(back.rotation.angle_to(&p.rotation) < 1e-3);
        // What a runtime leaves unfilled is no pose
        let none = xr::Posef {
            orientation: xr::Quaternionf::default(),
            ..xr::Posef::IDENTITY
        };
        assert!(pose(&none).is_none());
    }

    #[test]
    fn every_controllers_extension_is_asked_for_where_it_is_offered() {
        // All OpenXRS knows by name, and one it doesn't yet
        let mut has = xr::ExtensionSet::default();
        has.khr_vulkan_enable2 = true;
        has.meta_touch_controller_plus = true;
        has.fb_touch_controller_pro = true;
        has.bd_controller_interaction = true;
        has.bd_ultra_controller_interaction = true;
        has.khr_generic_controller = true;
        has.other = vec![
            b"XR_VALVE_frame_controller_interaction\0".to_vec(),
            b"XR_SOMEONE_else\0".to_vec(),
        ];
        let ask = wanted(&has);
        let names = ask.names();
        for profile in PROFILES {
            if let Some(e) = profile.extension {
                assert!(names.iter().any(|n| is(n, e)), "{e}");
            }
        }
        assert!(!names.iter().any(|n| is(n, "XR_SOMEONE_else")));
        assert!(wanted(&xr::ExtensionSet::default()).names().is_empty());
    }
}
