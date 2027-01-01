//! Common visualization utilities shared by the viewer and off-screen renderer.
//!
//! This module provides helpers for geometry synchronisation between
//! [`MjvScene`] instances,
//! in-place image flipping, and PNG export.
use log::warn;

use crate::wrappers::mj_visualization::{MjvGeom, MjvScene};
use crate::wrappers::mj_model::MjModel;
use crate::error::MjSceneError;

use std::fs::File;
use std::io::{self, BufWriter};
use std::path::Path;

/// Scale factor for converting normalized [0..1] depth to u16.
const DEPTH_U16_SCALE: f32 = u16::MAX as f32;

/// Copies geometry data from one [`MjvScene`] to another.
///
/// All geoms present in `src` are appended to the existing geoms in `dst`.
/// This is primarily used to overlay a secondary scene (e.g., user-drawn
/// decorations) onto the main simulation scene before rendering.
///
/// # Errors
///
/// Returns [`MjSceneError::SceneFull`] if the combined geom count would
/// exceed the destination scene's `maxgeom` capacity.
///
/// # Panics
/// Panics if `src` and `dst` were created for models that are not compatible
/// (see [`MjvScene::is_compatible_with_scene`]).
#[deprecated(since = "8.0.0", note = "will be removed in 9.0.0 due to geoms being synced directly, without a user scene")]
pub fn sync_geoms(src: &MjvScene, dst: &mut MjvScene) -> Result<(), MjSceneError> {
    // A copied mjvGeom keeps its objid, which the renderer uses as an unchecked index into the
    // DESTINATION scene's flex and skin arrays, sized by the model that scene was built for.
    assert!(
        src.is_compatible_with_scene(dst),
        "the two scenes were created for models that are not compatible"
    );

    let ffi_src = src.ffi();
    let ffi_dst = unsafe { dst.ffi_mut() };

    // Use i64 arithmetic to avoid silent i32 wrapping in release builds when
    // both ngeom values are large (though MuJoCo enforces ngeom <= maxgeom,
    // the sum of two scenes could still wrap an i32).
    let new_len_i64 = (ffi_dst.ngeom as i64) + (ffi_src.ngeom as i64);

    if new_len_i64 > ffi_dst.maxgeom as i64 {
        return Err(MjSceneError::SceneFull { capacity: ffi_dst.maxgeom })
    }

    // new_len_i64 <= maxgeom which is an i32, so the cast is safe.
    let new_len = new_len_i64 as i32;

    // Early-exit when there is nothing to copy so that we never
    // pass a potentially-null `geoms` pointer to copy_nonoverlapping, which
    // would be UB even with a count of 0 (malloc(0) may return null).
    if ffi_src.ngeom == 0 {
        return Ok(());
    }

    // SAFETY: ffi_src.ngeom > 0 guarantees that geoms was allocated by
    // mjv_makeScene (non-null). The overflow guard above ensures that
    // ffi_dst has enough room for ngeom additional elements. The two
    // scenes are distinct allocations so the ranges cannot overlap.
    // ffi_dst.ngeom >= 0 is guaranteed by MuJoCo's invariant, so the
    // cast to usize is safe.
    unsafe { std::ptr::copy_nonoverlapping(
        ffi_src.geoms,
        ffi_dst.geoms.add(ffi_dst.ngeom as usize),
        ffi_src.ngeom as usize
    ) };

    ffi_dst.ngeom = new_len;
    Ok(())
}

/// Appends user geoms ([`MjvGeom`]) to the rendered scene.
///
/// # Note
/// If the scene is already full, this will skip the geoms that would overflow the scene buffer.
/// A warning is logged only once per scene.
///
/// # Errors
/// Returns an error when any of the geoms to copy is invalid, in which case nothing is copied.
/// The skipped geoms are not checked.
///
/// The following errors are possible:
/// - [`MjSceneError::IndexOutOfBounds`] if:
///   - `matid` or `texid` is out of range (negative means none);
///   - `objid` of a flex or a skin is out of range (negative is also invalid);
///   - `size[1]..size[1] + size[2]` is outside the flex's faces, when the geom is a flex with `dataid >= 0`.
/// - [`MjSceneError::NanIndex`] if `size[1]` or `size[2]` of such a flex is NaN.
/// - [`MjSceneError::LabelTooLong`] if `label` has no NUL terminator.
pub fn copy_user_geoms(geoms: &[MjvGeom], target_scene: &mut MjvScene) -> Result<(), MjSceneError> {
    let max_geom = target_scene.maxgeom() as usize;
    let scene_n_geoms = target_scene.ngeom() as usize;
    let length_to_copy = geoms.len().min(max_geom - scene_n_geoms);

    // Like MuJoCo, warn only once per scene, otherwise each render would log.
    if length_to_copy < geoms.len() && target_scene.ffi().status == 0 {
        // SAFETY: the status only marks that the warning was issued.
        unsafe { target_scene.ffi_mut() }.status = 1;
        warn!(
            "the scene is full (maxgeom = {max_geom}): skipped {} of {} user geoms",
            geoms.len() - length_to_copy, geoms.len()
        );
    }

    if length_to_copy == 0 {
        return Ok(());
    }

    let geoms = &geoms[..length_to_copy];
    for geom in geoms {
        target_scene.check_geom(geom)?;
    }

    // SAFETY: 0 < length_to_copy <= maxgeom - ngeom.
    // Target buffer is part of the scene, thus no overlap can occur.
    unsafe {
        let ffi = target_scene.ffi_mut();
        std::ptr::copy_nonoverlapping(
            geoms.as_ptr(), ffi.geoms.add(scene_n_geoms),
            length_to_copy
        );
        ffi.ngeom += length_to_copy as i32;
    }
    Ok(())
}

/// Computes the depth near/far clip planes in metres from the model.
pub(crate) fn model_near_far(model: &MjModel) -> (f32, f32) {
    let map = &model.vis().map;
    let extent = model.stat().extent as f32;
    (map.znear * extent, map.zfar * extent)
}

/// Converts raw OpenGL depth values into distances in metres.
pub(crate) fn linearize_depth(depth: &mut [f32], near: f32, far: f32) {
    for value in depth {
        *value = near / (1.0 - *value * (1.0 - near / far));
    }
}

/// Returns the smallest and the largest value of `depth`.
pub(crate) fn depth_range(depth: &[f32]) -> (f32, f32) {
    depth.iter().fold((f32::INFINITY, f32::NEG_INFINITY), |(min, max), &x| (min.min(x), max.max(x)))
}

/// Encodes `depth` as big-endian `u16` samples, mapping `min..=max` to the full `u16` range.
/// An empty range results in all zeros.
pub(crate) fn encode_depth(depth: &[f32], min: f32, max: f32) -> Box<[u8]> {
    let range = max - min;
    depth.iter().flat_map(|&x| {
        let norm = if range == 0.0 { 0.0 } else { (x - min) / range };
        ((norm * DEPTH_U16_SCALE).clamp(0.0, DEPTH_U16_SCALE) as u16).to_be_bytes()
    }).collect()
}

/// Flips an image buffer vertically in-place.
///
/// OpenGL framebuffers store pixel data bottom-row-first, while most image
/// formats (PNG, BMP, etc.) expect top-row-first order. This function swaps
/// rows symmetrically around the horizontal centre so that the buffer ends up
/// in top-down layout, ready for encoding or display.
///
/// The function is generic over the element type `T`, so it works equally well
/// with `u8` (RGB/RGBA), `u16` (16-bit depth), `f32` (HDR), or any other
/// [`Sized`] type.
///
/// # Arguments
///
/// * `buffer` - Pixel data laid out as `height` consecutive rows, each
///   containing `row_len` elements of type `T`.
/// * `height` - Number of rows in the image.
/// * `row_len` - Number of `T` elements per row (e.g., `width * channels`
///   for interleaved colour data).
///
/// # Panics
///
/// Panics if `buffer.len() < height * row_len`.
pub fn flip_image_vertically<T>(buffer: &mut [T], height: usize, row_len: usize) {
    for i in 0..(height / 2) {
        let top_idx = i * row_len;
        let bottom_idx = (height - 1 - i) * row_len;
        let (top_split, bottom_split) = buffer.split_at_mut(bottom_idx);
        top_split[top_idx..top_idx + row_len].swap_with_slice(&mut bottom_split[0..row_len]);
    }
}

/// Encodes raw pixel data as a PNG image and writes it to a file.
///
/// This is a thin convenience wrapper around the [`png`] crate's encoder.
/// It creates (or overwrites) the file at `path`, writes the PNG header with
/// the given dimensions, colour type, bit depth, and compression settings,
/// then writes `data` as a single image.
///
/// # Arguments
///
/// * `path`        - Destination file path.
/// * `data`        - Raw pixel bytes in row-major, top-down order.
///   The caller is responsible for flipping the buffer first if
///   it came from an OpenGL readback (see [`flip_image_vertically`]).
/// * `width`       - Image width in pixels.
/// * `height`      - Image height in pixels.
/// * `color_type`  - PNG colour model (e.g., `png::ColorType::Rgb`).
/// * `bit_depth`   - Bits per channel (e.g., `png::BitDepth::Eight`).
/// * `compression` - PNG compression level (e.g., `png::Compression::Balanced`).
///
/// # Errors
///
/// Returns [`io::Error`] if the file cannot be created or PNG encoding fails.
pub fn write_png<P: AsRef<Path>>(
    path: P,
    data: &[u8],
    width: u32,
    height: u32,
    color_type: png::ColorType,
    bit_depth: png::BitDepth,
    compression: png::Compression
) -> io::Result<()> {
    let file = File::create(path)?;
    let w = BufWriter::new(file);

    let mut encoder = png::Encoder::new(w, width, height);
    encoder.set_color(color_type);
    encoder.set_depth(bit_depth);
    encoder.set_compression(compression);

    let mut writer = encoder
        .write_header()
        .map_err(io::Error::other)?;
    writer
        .write_image_data(data)
        .map_err(io::Error::other)?;

    writer.finish().map_err(io::Error::other)
}
