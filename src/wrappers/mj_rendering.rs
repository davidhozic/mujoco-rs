//! Definitions related to rendering.
use crate::{array_slice_dyn, getter_setter, mujoco_c::*};
use crate::util::{LockUnpoison, checked_c_len};
use crate::error::MjrContextError;

use super::mj_model::{MjModel, MjModelLayout, MjtTexture, MjtTextureRole};

use std::sync::{Arc, Mutex};
use std::ffi::CString;
use std::{iter, ptr};

/* Types */

/// These are the possible grid positions for text overlays. They are used as an argument to the function
/// `mjr_overlay`.
pub type MjtGridPos = mjtGridPos;

/// These are the possible framebuffers. They are used as an argument to the function `mjr_setBuffer`.
pub type MjtFramebuffer = mjtFramebuffer;

/// These are the depth mapping options. They are used as a value for the `readDepthMap` attribute of the
/// `mjrContext` struct, to control how the depth returned by `mjr_readPixels` is mapped from
/// `znear` to `zfar`.
pub type MjtDepthMap = mjtDepthMap;

/// These are the possible font sizes.
pub type MjtFontScale = mjtFontScale;

/// These are the possible font types.
pub type MjtFont = mjtFont;
/**********************************************************************************************************************/


/***********************************************************************************************************************
** MjrRectangle
***********************************************************************************************************************/
/// Axis-aligned rectangle (bottom-left corner + dimensions) used for off-screen and on-screen viewports.
pub type MjrRectangle = mjrRect;
impl MjrRectangle {
    /// Creates a new rectangle defined by its bottom-left corner (`left`, `bottom`) and
    /// its `width` and `height` in pixels.
    pub const fn new(left: i32, bottom: i32, width: i32, height: i32) -> Self {
        Self {
            left,
            bottom,
            width,
            height,
        }
    }
}

impl PartialEq for MjrRectangle {
    fn eq(&self, other: &Self) -> bool {
        self.left == other.left && self.bottom == other.bottom
            && self.width == other.width && self.height == other.height
    }
}
impl Eq for MjrRectangle {}

#[allow(clippy::derivable_impls)]  // MjrRectangle is a type alias of a foreign type; derive is not applicable
impl Default for MjrRectangle {
    fn default() -> Self {
        Self {
            left: 0,
            bottom: 0,
            width: 0,
            height: 0,
        }
    }
}


/***********************************************************************************************************************
** MjrContext
***********************************************************************************************************************/
/// Serializes calls that change the C static `context_count` in MuJoCo's code.
/// This happens in [`mjr_makeContext`], [`mjr_freeContext`]
///  and in C++ viewer's calls that create or free its context.
pub(crate) static CONTEXT_COUNTER_MUTEX: Mutex<()> = Mutex::new(());

/// Wraps `mjrContext`, the MuJoCo rendering context.
///
/// # Thread safety
/// `MjrContext` is `!Send` and `!Sync`. It must remain on the thread that owns the active
/// OpenGL context for its entire lifetime, because the underlying GL resources (textures,
/// renderbuffers, framebuffers) are bound to that GL context and thread. In particular:
///
/// - `new()` must be called while a valid GL context is current on the calling thread.
/// - All method calls, including `drop`, must happen on that same thread while the GL
///   context is still current. Dropping `MjrContext` on any other thread, or after the GL
///   context has been released, causes undefined behaviour.
///
/// # Model compatibility
/// Every method that takes a `&MjModel` must receive a model compatible with the one that built
/// this context. It is recommended to recreate the context when a model with a different structure
/// is used.
#[derive(Debug)]
pub struct MjrContext {
    ffi: Box<mjrContext>,
    pub(crate) layout: Arc<MjModelLayout>,
}

impl MjrContext {
    /// Creates and initializes a new rendering context for `model`.
    /// The font scale defaults to 100 %.
    ///
    /// # Note
    /// MuJoCo reports an error and stops the process when the OpenGL driver cannot allocate the
    /// offscreen or the shadow framebuffer for the sizes `model` requests, or when `model` declares
    /// more than `mjMAXTEXTURE` (1000) textures or more than `mjMAXMATERIAL - 2` (998) materials,
    /// one less with a skybox texture.
    ///
    /// # Safety
    /// A valid OpenGL context must exist and be current in the calling thread before calling
    /// this function. Calling without an active GL context causes MuJoCo to abort the process.
    /// The same GL context must also remain current when this `MjrContext` is dropped, and must
    /// remain on the same thread for the lifetime of this value.
    ///
    /// Any models used in the methods of [`MjrContext`] must be structurally
    /// compatible with the `model`. The methods will not check compatibility
    /// on their own.
    pub unsafe fn new(model: &MjModel) -> Self {
        // SAFETY: caller guarantees a valid GL context is current (documented above).
        // Box::new_uninit is fully initialized by mjr_defaultContext + mjr_makeContext
        // before assume_init. Global (C static) data is protected via `CONTEXT_COUNTER_MUTEX`.
        unsafe {
            let mut c = Box::new_uninit();
            mjr_defaultContext(c.as_mut_ptr());
            {
                let _lock = CONTEXT_COUNTER_MUTEX.lock_unpoison();
                mjr_makeContext(model.ffi(), c.as_mut_ptr(), MjtFontScale::mjFONTSCALE_100 as i32);
            }
            Self { ffi: c.assume_init(), layout: Arc::clone(model.layout()) }
        }
    }

    /// Set OpenGL framebuffer for rendering to mjFB_OFFSCREEN.
    pub fn offscreen(&mut self) -> &mut Self {
        self.set_buffer(MjtFramebuffer::mjFB_OFFSCREEN);
        self
    }

    /// Set OpenGL framebuffer for rendering to mjFB_WINDOW.
    pub fn window(&mut self) -> &mut Self {
        self.set_buffer(MjtFramebuffer::mjFB_WINDOW);
        self
    }

    /// Change font of existing context.
    pub fn change_font(&mut self, fontscale: MjtFontScale) {
        // SAFETY: self.ffi is a valid, fully initialized mjrContext.
        unsafe { mjr_changeFont(fontscale as i32, self.ffi_mut()) }
    }

    /// Add Aux buffer with given index to context; free previous Aux buffer.
    ///
    /// # Note
    /// MuJoCo reports an error and stops the process when `width` or `height` is above the OpenGL
    /// implementation's maximum renderbuffer size. A zero `width` or `height` creates no buffer.
    ///
    /// # Errors
    /// Returns [`MjrContextError::IndexOutOfBounds`] when `index >= mjNAUX` (10).
    ///
    /// # Panics
    /// Panics if `width` or `height` is larger than [`i32::MAX`].
    pub fn add_aux(&mut self, index: usize, width: u32, height: u32, samples: usize) -> Result<(), MjrContextError> {
        if index >= mjNAUX as usize {
            return Err(MjrContextError::IndexOutOfBounds { id: index, len: mjNAUX as usize });
        }
        let (width, height) = (checked_c_len::<i32, _>(width), checked_c_len::<i32, _>(height));
        // C clamps samples to GL_MAX_SAMPLES, thus it would be inconsistent panic just on i32 overflow.
        let samples = i32::try_from(samples).unwrap_or(i32::MAX);
        // SAFETY: index is bounds-checked above; self.ffi is valid.
        unsafe { mjr_addAux(index as i32, width, height, samples, self.ffi_mut()); }
        Ok(())
    }

    /// Resize offscreen buffers.
    ///
    /// # Panics
    /// Panics if `width` or `height` is larger than [`i32::MAX`].
    pub fn resize_offscreen(&mut self, width: u32, height: u32) {
        let (width, height) = (checked_c_len::<i32, _>(width), checked_c_len::<i32, _>(height));
        // SAFETY: self.ffi is a valid, fully initialized mjrContext.
        unsafe { mjr_resizeOffscreen(width, height, self.ffi_mut()); }
    }

    /// Re-upload texture to GPU, overwriting previous upload if any.
    ///
    /// # Errors
    /// Returns [`MjrContextError::IndexOutOfBounds`] if `texture_id >= model.ntex()`.
    pub fn upload_texture(&self, model: &MjModel, texture_id: usize) -> Result<(), MjrContextError> {
        self.upload_x(model, texture_id, model.ntex() as usize, mjr_uploadTexture)
    }

    /// Re-upload mesh to GPU, overwriting previous upload if any.
    ///
    /// # Errors
    /// Returns [`MjrContextError::IndexOutOfBounds`] if `mesh_id >= model.nmesh()`.
    pub fn upload_mesh(&self, model: &MjModel, mesh_id: usize) -> Result<(), MjrContextError> {
        self.upload_x(model, mesh_id, model.nmesh() as usize, mjr_uploadMesh)
    }

    /// Re-upload heightfield to GPU, overwriting previous upload if any.
    ///
    /// # Errors
    /// Returns [`MjrContextError::IndexOutOfBounds`] if `hfield_id >= model.nhfield()`.
    pub fn upload_hfield(&self, model: &MjModel, hfield_id: usize) -> Result<(), MjrContextError> {
        self.upload_x(model, hfield_id, model.nhfield() as usize, mjr_uploadHField)
    }

    /// Make the context's buffer current again.
    pub fn restore_buffer(&mut self) {
        // SAFETY: self.ffi is a valid, fully initialized mjrContext.
        unsafe { mjr_restoreBuffer(self.ffi_mut()); }
    }

    /// Sets the active OpenGL framebuffer to one of MuJoCo's two framebuffers.
    /// Prefer [`MjrContext::offscreen`] or [`MjrContext::window`] for the common cases.
    pub fn set_buffer(&mut self, framebuffer: MjtFramebuffer) {
        // SAFETY: self.ffi is a valid, fully initialized mjrContext.
        unsafe { mjr_setBuffer(framebuffer as i32, self.ffi_mut()); }
    }

    /// Read pixels from current OpenGL framebuffer to client buffer. The `rgb` array is of size
    /// `[viewport.width * viewport.height * 3]`, while `depth` is of size
    /// `[viewport.width * viewport.height]`.
    ///
    /// # Errors
    /// Returns [`MjrContextError::InvalidViewport`] if the viewport has negative
    /// dimensions, or [`MjrContextError::BufferTooSmall`] if `rgb` or `depth`
    /// buffers are too small.
    pub fn read_pixels(
        &self,
        rgb: Option<&mut [u8]>,
        depth: Option<&mut [f32]>,
        viewport: &MjrRectangle,
    ) -> Result<(), MjrContextError> {
        if viewport.width < 0 || viewport.height < 0 {
            return Err(MjrContextError::InvalidViewport {
                width: viewport.width,
                height: viewport.height,
            });
        }
        // Either product can wrap on a 32-bit target, which would let a short buffer pass.
        let overflow = || MjrContextError::InvalidViewport {
            width: viewport.width,
            height: viewport.height,
        };
        let size = (viewport.width as usize)
            .checked_mul(viewport.height as usize)
            .ok_or_else(overflow)?;
        if let Some(buf) = rgb.as_ref() {
            let needed = size.checked_mul(3).ok_or_else(overflow)?;
            if buf.len() < needed {
                return Err(MjrContextError::BufferTooSmall {
                    name: "rgb",
                    got: buf.len(),
                    needed,
                });
            }
        }
        if let Some(buf) = depth.as_ref()
            && buf.len() < size
        {
            return Err(MjrContextError::BufferTooSmall {
                name: "depth",
                got: buf.len(),
                needed: size,
            });
        }

        // SAFETY: viewport dimensions are validated above; buffer sizes are checked;
        // null is passed for None options. self.ffi is a valid context.
        unsafe {
            mjr_readPixels(
                rgb.map_or(ptr::null_mut(), |x| x.as_mut_ptr()),
                depth.map_or(ptr::null_mut(), |x| x.as_mut_ptr()),
                *viewport, self.ffi()
            )
        }
        Ok(())
    }

    /// Set Aux buffer for custom OpenGL rendering (call restoreBuffer when done).
    ///
    /// # Errors
    /// - [`MjrContextError::IndexOutOfBounds`] when `index >= mjNAUX` (10).
    /// - [`MjrContextError::NoAuxBuffer`] when no Aux buffer exists at `index` (see
    ///   [`MjrContext::add_aux`]).
    pub fn set_aux(&mut self, index: usize) -> Result<(), MjrContextError> {
        if index >= mjNAUX as usize {
            return Err(MjrContextError::IndexOutOfBounds { id: index, len: mjNAUX as usize });
        }
        if self.ffi().auxFBO[index] == 0 {
            return Err(MjrContextError::NoAuxBuffer { id: index });
        }
        // SAFETY: index is bounds-checked above; self.ffi is valid.
        unsafe { mjr_setAux(index as i32, self.ffi_mut()); }
        Ok(())
    }

    /// Draws a text overlay. The optional `overlay2` parameter displays additional overlay, next to `overlay`.
    ///
    /// # Errors
    /// Returns [`MjrContextError::NonAsciiText`] with the rejected text if `overlay` or `overlay2`
    /// contains a byte at or above 0x7F (non-ASCII or DEL).
    ///
    /// # Panics
    /// Panics if `overlay` or `overlay2` contains a NUL byte.
    pub fn overlay(
        &mut self, font: MjtFont, gridpos: MjtGridPos, viewport: MjrRectangle,
        overlay: &str, overlay2: Option<&str>
    ) -> Result<(), MjrContextError>
    {
        // C indexes charWidth/charWidthBig (127 entries) with each byte.
        if let Some(text) = iter::once(overlay).chain(overlay2).find(|text| text.bytes().any(|b| b >= 0x7F)) {
            return Err(MjrContextError::NonAsciiText(text.to_owned()));
        }

        let c_overlay = CString::new(overlay).unwrap();
        let c_overlay2 = overlay2.map(|x| CString::new(x).unwrap());

        // SAFETY: CString pointers are valid for the duration of the call;
        // null is passed for None overlay2. self.ffi is a valid context.
        unsafe { mjr_overlay(
            font as i32, gridpos as i32, viewport,
            c_overlay.as_ptr(),
            c_overlay2.as_ref().map_or(std::ptr::null(), |x| x.as_ptr()),
            self.ffi()
        ); }
        Ok(())
    }

    /// Reports whether `model` has the [`MjModelLayout`] of the model that created this context.
    pub fn is_compatible_with_model(&self, model: &MjModel) -> bool {
        self.layout == *model.layout()
    }

    /// Reports whether `model` has the mesh, heightfield and texture part of the [`MjModelLayout`]
    /// of the model that created this context.
    pub fn is_asset_compatible_with_model(&self, model: &MjModel) -> bool {
        self.layout.is_asset_equal(model.layout())
    }

    /// Reference to the wrapped FFI struct.
    pub fn ffi(&self) -> &mjrContext {
        &self.ffi
    }

    /// Mutable reference to the wrapped FFI struct.
    ///
    /// # Safety
    /// Modifying the underlying FFI struct directly can break the invariants
    /// upheld by the `mujoco-rs` wrappers and cause undefined behavior.
    pub unsafe fn ffi_mut(&mut self) -> &mut mjrContext {
        &mut self.ffi
    }

    /// Common implementation of GPU upload methods. Specific item upload is made
    /// by giving the corresponding `mjr_uploadX` to `upload_fn`.
    fn upload_x(
        &self, model: &MjModel, item_id: usize, n_items: usize,
        upload_fn: unsafe extern "C" fn (m: *const mjModel, con: *const mjrContext, id: ::std::ffi::c_int)
    ) -> Result<(), MjrContextError>
    {
        if item_id >= n_items {
            return Err(MjrContextError::IndexOutOfBounds { id: item_id, len: n_items });
        }
        // SAFETY: item_id is bounds-checked above; model and context are valid.
        unsafe { upload_fn(model.ffi(), self.ffi(), item_id as i32); }
        Ok(())
    }
}

/// Array slices.
impl MjrContext {
    array_slice_dyn! {
        textureType: as_ptr as_mut_ptr &[MjtTexture [force]; "type of texture"; ffi().ntexture],
        (mut = unsafe) skinvertVBO: &[u32; "skin vertex position VBOs"; ffi().nskin],
        (mut = unsafe) skinnormalVBO: &[u32; "skin vertex normal VBOs"; ffi().nskin],
        (mut = unsafe) skintexcoordVBO: &[u32; "skin vertex texture coordinate VBOs"; ffi().nskin],
        (mut = unsafe) skinfaceVBO: &[u32; "skin face index VBOs"; ffi().nskin]
    }
}

impl MjrContext {
    getter_setter! {get, [
        [ffi] lineWidth: f32; "line width for wireframe rendering.";
        [ffi] shadowClip: f32; "clipping radius for directional lights.";
        [ffi] shadowScale: f32; "fraction of light cutoff for spot lights.";
        [ffi] fogStart: f32; "fog start = stat.extent * vis.map.fogstart.";
        [ffi] fogEnd: f32; "fog end = stat.extent * vis.map.fogend.";
        [ffi] shadowSize: i32; "size of shadow map texture.";
        [ffi] offWidth: i32; "width of offscreen buffer.";
        [ffi] offHeight: i32; "height of offscreen buffer.";
        [ffi] offSamples: i32; "number of offscreen buffer multisamples.";
        // The zeroed state that mjr_defaultContext leaves has no mjtFontScale variant, but only
        // Drop can reach it: new() and ffi_mut() are unsafe and change_font() takes the enum.
        [ffi] fontScale: MjtFontScale [force]; "font scale.";
        [ffi] offFBO: u32; "offscreen framebuffer object.";
        [ffi] offFBO_r: u32; "offscreen framebuffer for resolving multisamples.";
        [ffi] offColor: u32; "offscreen color buffer.";
        [ffi] offColor_r: u32; "offscreen color buffer for resolving multisamples.";
        [ffi] offDepthStencil: u32; "offscreen depth and stencil buffer.";
        [ffi] offDepthStencil_r: u32; "offscreen depth and stencil buffer for multisamples.";
        [ffi] shadowFBO: u32; "shadow map framebuffer object.";
        [ffi] shadowTex: u32; "shadow map texture.";
        [ffi] ntexture: i32; "number of allocated textures.";
        [ffi] basePlane: u32; "all planes from model.";
        [ffi] baseMesh: u32; "all meshes from model.";
        [ffi] baseHField: u32; "all height fields from model.";
        [ffi] baseBuiltin: u32; "all builtin geoms, with quality from model.";
        [ffi] baseFontNormal: u32; "normal font.";
        [ffi] baseFontShadow: u32; "shadow font.";
        [ffi] baseFontBig: u32; "big font.";
        [ffi] rangePlane: i32; "all planes from model.";
        [ffi] rangeMesh: i32; "all meshes from model.";
        [ffi] rangeHField: i32; "all hfields from model.";
        [ffi] rangeBuiltin: i32; "all builtin geoms, with quality from model.";
        [ffi] rangeFont: i32; "all characters in font.";
        [ffi] nskin: i32; "number of skins.";
        [ffi] charHeight: i32; "character heights: normal and shadow.";
        [ffi] charHeightBig: i32; "character heights: big.";
        [ffi] windowSamples: i32; "number of samples for default/window framebuffer.";
        [ffi] currentBuffer: i32; "currently active framebuffer: mjFB_WINDOW or mjFB_OFFSCREEN.";
        [ffi] readPixelFormat: i32; "default color pixel format for mjr_readPixels.";
        [ffi] readDepthMap: MjtDepthMap [force]; "depth mapping.";
    ]}

    getter_setter! {get, [
        [ffi] glInitialized: bool; "whether OpenGL is initialized.";
        [ffi] windowAvailable: bool; "whether the default/window framebuffer is available.";
        [ffi] windowStereo: bool; "whether stereo is available for the default/window framebuffer.";
    ]}

    getter_setter! {get, set, [
        [ffi, ffi_mut] windowDoublebuffer: bool; "whether the default/window framebuffer is double buffered.";
    ]}

    getter_setter! {get, [
        [ffi] (allow_mut = false) fogRGBA: &[f32; 4]; "fog rgba.";
        [ffi] (allow_mut = false) auxWidth: &[i32; mjNAUX as usize]; "auxiliary buffer width.";
        [ffi] (allow_mut = false) auxHeight: &[i32; mjNAUX as usize]; "auxiliary buffer height.";
        [ffi] (allow_mut = false) auxSamples: &[i32; mjNAUX as usize]; "auxiliary buffer multisamples.";
        [ffi] (allow_mut = false) auxFBO: &[u32; mjNAUX as usize]; "auxiliary framebuffer object.";
        [ffi] (allow_mut = false) auxFBO_r: &[u32; mjNAUX as usize]; "auxiliary framebuffer object for resolving.";
        [ffi] (allow_mut = false) auxColor: &[u32; mjNAUX as usize]; "auxiliary color buffer.";
        [ffi] (allow_mut = false) auxColor_r: &[u32; mjNAUX as usize]; "auxiliary color buffer for resolving.";
        [ffi] (allow_mut = false) mat_texid: &[i32; (mjMAXMATERIAL * MjtTextureRole::mjNTEXROLE as u32) as usize]; "material texture ids (-1: no texture).";
        [ffi] (allow_mut = false) mat_texuniform: &[i32; mjMAXMATERIAL as usize]; "uniform cube mapping.";
        [ffi] (allow_mut = false) mat_texrepeat: &[f32; (mjMAXMATERIAL * 2) as usize]; "texture repetition for 2d mapping.";
        [ffi] (allow_mut = false) texture: &[u32; mjMAXTEXTURE as usize]; "texture names.";
        [ffi] (allow_mut = false) charWidth: &[i32; 127]; "character widths: normal and shadow.";
        [ffi] (allow_mut = false) charWidthBig: &[i32; 127]; "character widths: big.";
    ]}
}

impl Drop for MjrContext {
    fn drop(&mut self) {
        // SAFETY: self.ffi was fully initialized in new() and has not been freed.
        // Global (C static) data is protected via `CONTEXT_COUNTER_MUTEX`.
        unsafe {
            let _lock = CONTEXT_COUNTER_MUTEX.lock_unpoison();
            mjr_freeContext(self.ffi.as_mut());
        }
    }
}
