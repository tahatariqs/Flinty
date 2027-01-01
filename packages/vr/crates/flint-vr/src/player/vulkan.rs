//! The GPU an OpenXR runtime opens, as wgpu's: the runtime makes the Vulkan
//! instance and device itself (`XR_KHR_vulkan_enable2`), with what wgpu asks
//! for and what it needs of its own, and wgpu is handed both. The window and
//! the renderer then draw with the device the headset is plugged into.

use super::openxr::XrResult;
use ::openxr as xr;
use anyhow::{anyhow, bail, Context, Result};
use ash::vk::{self, Handle};
use flint_render::GpuParts;
use wgpu::hal::api::Vulkan;
use wgpu::hal::vulkan as hal;

/// What a session is made on.
#[derive(Clone, Copy)]
pub struct Raw {
    instance: vk::Instance,
    physical: vk::PhysicalDevice,
    device: vk::Device,
    family: u32,
}

impl Raw {
    pub fn session(&self) -> xr::vulkan::SessionCreateInfo {
        xr::vulkan::SessionCreateInfo {
            instance: self.instance.as_raw() as _,
            physical_device: self.physical.as_raw() as _,
            device: self.device.as_raw() as _,
            queue_family_index: self.family,
            queue_index: 0,
        }
    }
}

fn version(v: u32) -> xr::Version {
    xr::Version::new(
        vk::api_version_major(v) as u16,
        vk::api_version_minor(v) as u16,
        0,
    )
}

/// Open the GPU `system`'s headset is plugged into.
pub fn open(instance: &xr::Instance, system: xr::SystemId) -> Result<(GpuParts, Raw)> {
    // Asked before anything is made, as the extension has it
    let wants = instance
        .graphics_requirements::<xr::Vulkan>(system)
        .said("what Vulkan the headset needs")?;
    // SAFETY: the system's own Vulkan loader, kept loaded by every handle
    // made through it (wgpu's instance holds the entry).
    let entry = unsafe { ash::Entry::load() }.context("no Vulkan on this machine")?;
    // SAFETY: a plain query.
    let has = unsafe { entry.try_enumerate_instance_version() }
        .context("Vulkan's version")?
        .unwrap_or(vk::API_VERSION_1_0);
    // wgpu's own choice: 1.3 to any loader that knows of more than 1.0
    let api = match has {
        v if v < vk::API_VERSION_1_1 => vk::API_VERSION_1_0,
        _ => vk::API_VERSION_1_3,
    };
    if version(has) < wants.min_api_version_supported {
        bail!(
            "the headset needs Vulkan {}, and this machine has {}",
            wants.min_api_version_supported,
            version(has)
        );
    }
    let flags = wgpu::InstanceFlags::empty();
    let extensions = hal::Instance::desired_extensions(&entry, api, flags)
        .map_err(|e| anyhow!("Vulkan's extensions: {e}"))?;
    let names: Vec<_> = extensions.iter().map(|e| e.as_ptr()).collect();
    let app = vk::ApplicationInfo::default()
        .application_name(c"Flint")
        .engine_name(c"Flint")
        .api_version(api);
    let info = vk::InstanceCreateInfo::default()
        .application_info(&app)
        .enabled_extension_names(&names);
    // SAFETY: the two are one C function type, by two crates' names.
    let get: xr::sys::platform::VkGetInstanceProcAddr =
        unsafe { std::mem::transmute(entry.static_fn().get_instance_proc_addr) };
    // SAFETY: `info` and all it points to live through the call, and the
    // handle made is owned by `raw` and then by wgpu's instance, which
    // destroys it when the last of wgpu's own goes.
    let raw = unsafe {
        let made = instance
            .create_vulkan_instance(system, get, &info as *const _ as *const _)
            .said("the headset's Vulkan instance")?
            .map_err(|e| anyhow!("Vulkan: {}", vk::Result::from_raw(e)))?;
        ash::Instance::load(entry.static_fn(), vk::Instance::from_raw(made as _))
    };
    // SAFETY: `raw` is the instance just made from `entry`, with these
    // extensions, for this version.
    let ours = unsafe {
        hal::Instance::from_raw(
            entry.clone(),
            raw.clone(),
            api,
            0,
            None,
            extensions,
            flags,
            Default::default(),
            false,
            None,
        )
    }
    .map_err(|e| anyhow!("wgpu on the headset's Vulkan: {e}"))?;
    // SAFETY: the instance is this one's own.
    let physical = unsafe {
        let it = instance
            .vulkan_graphics_device(system, raw.handle().as_raw() as _)
            .said("which GPU the headset is plugged into")?;
        vk::PhysicalDevice::from_raw(it as _)
    };
    let exposed = ours
        .expose_adapter(physical)
        .context("the headset's GPU can't draw for wgpu")?;
    // SAFETY: a wgpu instance around the one made above, and the adapter it
    // just exposed.
    let (ours, adapter) = unsafe {
        let ours = wgpu::Instance::from_hal::<Vulkan>(ours);
        let adapter = ours.create_adapter_from_hal(exposed);
        (ours, adapter)
    };
    let (features, limits) = GpuParts::wanted(&adapter);

    // SAFETY: queries of a device of this instance.
    let families = unsafe { raw.get_physical_device_queue_family_properties(physical) };
    let family = families
        .iter()
        .position(|f| {
            f.queue_flags
                .contains(vk::QueueFlags::GRAPHICS | vk::QueueFlags::COMPUTE)
        })
        .context("the headset's GPU has no queue that draws")? as u32;
    let memory = wgpu::MemoryHints::default();
    let (open, device) = {
        // SAFETY: nothing is destroyed through the adapter borrowed here.
        let inner = unsafe { adapter.as_hal::<Vulkan>() }.context("the adapter is Vulkan's")?;
        let extensions = inner.required_device_extensions(features);
        let names: Vec<_> = extensions.iter().map(|e| e.as_ptr()).collect();
        let mut asked = inner.physical_device_features(&extensions, features);
        let queues = [vk::DeviceQueueCreateInfo::default()
            .queue_family_index(family)
            .queue_priorities(&[1.0])];
        let info = asked.add_to_device_create(
            vk::DeviceCreateInfo::default()
                .queue_create_infos(&queues)
                .enabled_extension_names(&names),
        );
        // SAFETY: as the instance's: everything pointed to lives through
        // the call, and wgpu owns the device from here on.
        unsafe {
            let made = instance
                .create_vulkan_device(
                    system,
                    get,
                    physical.as_raw() as _,
                    &info as *const _ as *const _,
                )
                .said("the headset's Vulkan device")?
                .map_err(|e| anyhow!("Vulkan: {}", vk::Result::from_raw(e)))?;
            let device = ash::Device::load(raw.fp_v1_0(), vk::Device::from_raw(made as _));
            let handle = device.handle();
            let open = inner
                .device_from_raw(
                    device,
                    None,
                    &extensions,
                    features,
                    &limits,
                    &memory,
                    family,
                    0,
                )
                .map_err(|e| anyhow!("wgpu on the headset's device: {e}"))?;
            (open, handle)
        }
    };
    // SAFETY: the device was made from this adapter, with these features
    // and limits.
    let (device_ours, queue) = unsafe {
        adapter.create_device_from_hal(
            open,
            &wgpu::DeviceDescriptor {
                label: Some("Flint Device (headset)"),
                required_features: features,
                required_limits: limits,
                memory_hints: memory,
                ..Default::default()
            },
        )
    }
    .context("wgpu on the headset's device")?;
    let raw = Raw {
        instance: raw.handle(),
        physical,
        device,
        family,
    };
    Ok((
        GpuParts {
            instance: ours,
            adapter,
            device: device_ours,
            queue,
        },
        raw,
    ))
}

/// Vulkan's name for a format a headset shows, of the two every runtime
/// has.
pub fn format_of(format: wgpu::TextureFormat) -> Option<u32> {
    match format {
        wgpu::TextureFormat::Bgra8UnormSrgb => Some(vk::Format::B8G8R8A8_SRGB.as_raw() as u32),
        wgpu::TextureFormat::Rgba8UnormSrgb => Some(vk::Format::R8G8B8A8_SRGB.as_raw() as u32),
        _ => None,
    }
}

/// One of a swapchain's images as a texture of wgpu's. The runtime owns it:
/// letting go of the texture leaves it be.
///
/// # Safety
///
/// `image` must be a live image of `device`, of this format, size and layer
/// count, made to be drawn to, sampled and copied from, and must outlive
/// every use of the texture.
pub unsafe fn texture(
    device: &wgpu::Device,
    image: u64,
    format: wgpu::TextureFormat,
    size: (u32, u32),
    layers: u32,
) -> Result<wgpu::Texture> {
    use wgpu::TextureUses as Uses;
    let extent = wgpu::Extent3d {
        width: size.0,
        height: size.1,
        depth_or_array_layers: layers,
    };
    let desc = wgpu::hal::TextureDescriptor {
        label: None,
        size: extent,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: Uses::COLOR_TARGET | Uses::RESOURCE | Uses::COPY_SRC,
        memory_flags: wgpu::hal::MemoryFlags::empty(),
        view_formats: Vec::new(),
    };
    // SAFETY: the caller's word for the image; the drop callback does
    // nothing, so wgpu never destroys it.
    let inner = unsafe {
        let hal = device
            .as_hal::<Vulkan>()
            .context("the device is Vulkan's")?;
        hal.texture_from_raw(
            vk::Image::from_raw(image),
            &desc,
            Some(Box::new(|| {})),
            hal::TextureMemory::External,
        )
    };
    // SAFETY: the same image and description; an image a runtime lends is
    // in the layout of a colour attachment.
    Ok(unsafe {
        device.create_texture_from_hal::<Vulkan>(
            inner,
            &wgpu::TextureDescriptor {
                label: Some("Headset Image"),
                size: extent,
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING
                    | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
            },
            Uses::COLOR_TARGET,
        )
    })
}
