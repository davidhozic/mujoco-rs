//! Module related to implementation of the [`Viewer`]. For implementation of the C++ wrapper,
//! see [`crate::cpp_viewer::MjViewerCpp`] (enabled by the `cpp-viewer` cargo feature).

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
#[cfg(feature = "viewer-ui")] use std::ffi::CString;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};
use std::collections::BTreeSet;
use std::ops::{DerefMut, Range};
use std::num::NonZero;
use std::error::Error;
use std::fmt::Display;
use std::borrow::Cow;

use winit::event::{ElementState, KeyEvent, Modifiers, MouseButton, MouseScrollDelta, WindowEvent};
#[cfg(feature = "viewer-ui")] use glutin::display::{GetGlDisplay, GlDisplay};
#[cfg(feature = "viewer-ui")] use egui_glow::glow::{self, HasContext};
use winit::platform::pump_events::EventLoopExtPumpEvents;
use glutin::surface::{GlSurface, Surface, WindowSurface};
use glutin::prelude::PossiblyCurrentGlContext;
use winit::keyboard::{KeyCode, PhysicalKey};
use log::{debug, error, info, warn};
use winit::event_loop::EventLoop;
use winit::dpi::PhysicalPosition;
use winit::window::Fullscreen;
use bitflags::bitflags;

use crate::wrappers::mj_rendering::{MjrContext, MjrRectangle, MjtFont, MjtFontScale, MjtGridPos};
use crate::util::{optional_sparse_addr_range, LockUnpoison, ThreeWayMerge};
use crate::vis_common::{sync_geoms, flip_image_vertically, write_png};
use crate::wrappers::mj_auxiliary::{MjVisual, MjStatistic};
use crate::winit_gl_base::{RenderBaseGlState, RenderBase};
use crate::wrappers::mj_primitive::{MjtNum, MjtSize};
use crate::wrappers::mj_data::{MjData, MjtState};
use crate::wrappers::mj_model::traits::ModelType;
use crate::{builder_setters, mujoco_version};
use crate::wrappers::mj_option::MjOption;
use crate::wrappers::mj_visualization::*;
use crate::wrappers::mj_editing::MjSpec;
use crate::wrappers::mj_model::MjModel;


#[cfg(feature = "viewer-ui")]
mod ui;

// Re-export egui for user convenience when using custom UI callbacks
#[cfg(feature = "viewer-ui")]
pub use egui;


// Rust native viewer
const MJ_VIEWER_DEFAULT_SIZE_PX: (u32, u32) = (1280, 720);
const DOUBLE_CLICK_WINDOW_MS: u128 = 250;
const TOUCH_BAR_ZOOM_FACTOR: f64 = 0.1;
const FPS_SMOOTHING_FACTOR: f64 = 0.1;
const REALTIME_FACTOR_SMOOTHING_FACTOR: f64 = 0.1;
const REALTIME_FACTOR_DISPLAY_THRESHOLD: f64 = 0.02;

/// How much extra room to create in the internal [`MjvScene`]. Useful for drawing labels, etc.
pub(crate) const EXTRA_SCENE_GEOM_SPACE: usize = 2000;

const HELP_MENU_TITLES: &str = concat!(
    "Toggle help\n",
    "Toggle info\n",
    "Toggle v-sync\n",
    "Toggle realtime check\n",
    "Toggle full screen\n",
    "Free camera\n",
    "Track camera\n",
    "Camera orbit\n",
    "Camera pan\n",
    "Camera look at\n",
    "Zoom\n",
    "Object select\n",
    "Selection rotate\n",
    "Selection translate\n",
    "Exit\n",
    "Reset simulation\n",
    "Cycle cameras\n",
    "Visualization toggles",
);

const HELP_MENU_VALUES: &str = concat!(
    "F1\n",
    "F2\n",
    "F3\n",
    "F4\n",
    "F5\n",
    "Escape\n",
    "Control + Alt + double-left click\n",
    "Left drag\n",
    "Right [+Shift] drag\n",
    "Alt + double-left click\n",
    "Scroll, middle drag\n",
    "Double-left click\n",
    "Control + [Shift] + drag\n",
    "Control + Alt + [Shift] + drag\n",
    "Control + Q\n",
    "Backspace\n",
    "[ ]\n",
    "See Viewer docs"
);

// Compile-time check: HELP_MENU_TITLES and HELP_MENU_VALUES must have the same
// number of newline-delimited entries, otherwise the help overlay misaligns.
const fn count_byte(s: &[u8], target: u8) -> usize {
    let mut count = 0;
    let mut i = 0;
    while i < s.len() {
        if s[i] == target {
            count += 1;
        }
        i += 1;
    }
    count
}
const _: () = assert!(
    count_byte(HELP_MENU_TITLES.as_bytes(), b'\n')
        == count_byte(HELP_MENU_VALUES.as_bytes(), b'\n'),
    "HELP_MENU_TITLES and HELP_MENU_VALUES must have the same number of lines"
);

/// Returns the ranges of the mesh with `mesh_id` in the polygon, polygon vertex and polygon map arrays.
fn mesh_polygon_ranges(model: &MjModel, mesh_id: usize) -> [Range<usize>; 3] {
    let range = |adr: i32, num: i32| adr as usize..(adr + num) as usize;
    // The parts of one mesh are contiguous.
    let packed = |adr: &[i32], num: &[i32]| adr.first().map_or(0..0, |&start| range(start, num.iter().sum()));

    let poly = range(model.mesh_polyadr()[mesh_id], model.mesh_polynum()[mesh_id]);
    let vert = range(model.mesh_vertadr()[mesh_id], model.mesh_vertnum()[mesh_id]);
    let polyvert = packed(&model.mesh_polyvertadr()[poly.clone()], &model.mesh_polyvertnum()[poly.clone()]);
    let polymap = packed(&model.mesh_polymapadr()[vert.clone()], &model.mesh_polymapnum()[vert]);
    [poly, polyvert, polymap]
}

/// Translates the `display_scale` of a high-dpi display (1.0 being normal) into MuJoCo's font size,
/// that approximately follows the auto-scaling of egui's font.
fn high_dpi_font_size(display_scale: f64) -> MjtFontScale {
    match display_scale {
        ..1.25 => MjtFontScale::mjFONTSCALE_100,
        ..1.75 => MjtFontScale::mjFONTSCALE_150,
        ..2.25 => MjtFontScale::mjFONTSCALE_200,
        ..2.75 => MjtFontScale::mjFONTSCALE_250,
        _      => MjtFontScale::mjFONTSCALE_300,
    }
}

/// Errors that can occur when initializing or running the MuJoCo viewer.
#[derive(Debug)]
#[non_exhaustive]
pub enum ViewerError {
    /// The event loop failed to initialize.
    EventLoopError(winit::error::EventLoopError),
    /// A glutin operation failed.
    GlutinError(glutin::error::Error),
    /// Returned when the egui painter (OpenGL UI renderer) fails to initialize.
    PainterInitError(String),
    /// OpenGL / window initialization failed.
    GlInitFailed(crate::error::GlInitError),
    /// A scene operation failed (e.g. user-scene sync overflowed the geom buffer).
    SceneError(crate::error::MjSceneError),
    /// A rendering-context operation failed (e.g. a pixel-read buffer is too small or the
    /// viewport has invalid dimensions).
    ContextError(crate::error::MjrContextError),
    /// The model is not compatible with the viewer's passive model.
    /// Call [`ViewerSharedState::sync_model`] or [`ViewerSharedState::sync_data`] first.
    IncompatibleModel,
    /// The asset ID is out of range.
    IndexOutOfBounds {
        /// The ID that was supplied.
        id: usize,
        /// The number of assets in the model (the valid range is `0..len`).
        len: usize,
    },
}

/// Formats a human-readable description of the viewer error.
impl Display for ViewerError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::EventLoopError(_) => write!(f, "event loop failed to initialize"),
            Self::GlutinError(_) => write!(f, "glutin operation failed"),
            Self::PainterInitError(e) => write!(f, "failed to initialize egui painter: {e}"),
            Self::GlInitFailed(_) => write!(f, "GL initialization failed"),
            Self::SceneError(_) => write!(f, "scene operation failed"),
            Self::ContextError(_) => write!(f, "rendering context operation failed"),
            Self::IncompatibleModel => write!(f, "the model is not compatible with the passive model: call sync_model / sync_data first"),
            Self::IndexOutOfBounds { id, len } => write!(f, "asset id {id} is out of range [0, {len})"),
        }
    }
}

/// Provides the underlying error source, if any.
impl Error for ViewerError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::EventLoopError(e) => Some(e),
            Self::GlutinError(e) => Some(e),
            Self::PainterInitError(_) => None,
            Self::GlInitFailed(e) => Some(e),
            Self::SceneError(e) => Some(e),
            Self::ContextError(e) => Some(e),
            Self::IncompatibleModel | Self::IndexOutOfBounds { .. } => None,
        }
    }
}

/// Converts an [`MjSceneError`](crate::error::MjSceneError) into [`ViewerError::SceneError`].
impl From<crate::error::MjSceneError> for ViewerError {
    fn from(e: crate::error::MjSceneError) -> Self {
        Self::SceneError(e)
    }
}

/// Converts a [`GlInitError`](crate::error::GlInitError) into [`ViewerError::GlInitFailed`].
impl From<crate::error::GlInitError> for ViewerError {
    fn from(e: crate::error::GlInitError) -> Self {
        Self::GlInitFailed(e)
    }
}

/// Converts an [`MjrContextError`](crate::error::MjrContextError) into [`ViewerError::ContextError`].
impl From<crate::error::MjrContextError> for ViewerError {
    fn from(e: crate::error::MjrContextError) -> Self {
        Self::ContextError(e)
    }
}

/// Converts a [`glutin::error::Error`] into [`ViewerError::GlutinError`].
impl From<glutin::error::Error> for ViewerError {
    fn from(e: glutin::error::Error) -> Self {
        Self::GlutinError(e)
    }
}

/// Internal state that is used by [`Viewer`] to store
/// [`MjData`]-related state. This is separate from [`Viewer`]
/// to allow use in multi-threaded programs, where the physics part
/// runs in another thread and syncs the state with the viewer
/// running in the main thread.
/// 
/// The state can be obtained through [`Viewer::state`], which will return a reference to an `Arc<Mutex<ViewerSharedState>>`
/// instance. For scoped access, you may also use [`Viewer::with_state_lock`].
#[derive(Debug)]
pub struct ViewerSharedState {
    /// This attribute, [`ViewerSharedState::data_passive`] and [`ViewerSharedState::data_passive_state_old`]
    /// are used together to detect changes made to the state within the viewer.
    /// This can happen due to changes made through the UI to joints, equalities, actuators, etc.
    data_passive_state: Box<[MjtNum]>,
    data_passive_state_old: Box<[MjtNum]>,
    pub(crate) data_passive: MjData<Box<MjModel>>,
    pert: MjvPerturb,
    running: Arc<AtomicBool>,
    user_scene: MjvScene,

    /* Internals */
    last_sync_time: Instant,
    /// Time factor representing the ratio of viewer syncs with model's selected timestep.
    realtime_factor_smooth: f64,
    /// Preallocated buffer for storing the new [`MjData`] state.
    data_state_buffer: Box<[MjtNum]>,
    /// Timestamp when physics options (opt) were last synced
    last_opt_sync_time: Instant,
    /// Timestamp when visualization options (vis) were last synced
    last_vis_sync_time: Instant,
    /// Timestamp when statistics (stat) were last synced
    last_stat_sync_time: Instant,

    /* Model parameter change tracking */
    prev_opt: MjOption,
    prev_vis: MjVisual,
    prev_stat: MjStatistic,

    /* Pending GPU asset re-uploads: contains the IDs to upload on the next render call */
    texture_reupload_pending: BTreeSet<usize>,
    mesh_reupload_pending: BTreeSet<usize>,
    hfield_reupload_pending: BTreeSet<usize>,

    /// Used to skip processing until a new scene has been created inside [`Viewer::update_scene`].
    /// The latter method clears this dirty flag.
    model_reloaded: bool,
}

impl ViewerSharedState {
    fn new(model: &MjModel, max_user_geom: usize) -> Self {
        // Empty values to avoid unnecessary double creation
        let empty: Box<[MjtNum]> = vec![].into_boxed_slice();
        let empty_model = Box::new(MjSpec::new().compile().unwrap());
        let empty_data = MjData::new(empty_model);
        let empty_scene = MjvScene::new(empty_data.model(), 0);

        let mut shared_state = Self {
            data_passive: empty_data,
            data_passive_state: empty.clone(),
            data_passive_state_old: empty.clone(),
            data_state_buffer: empty,
            user_scene: empty_scene,
            pert: MjvPerturb::default(),
            running: Arc::new(AtomicBool::new(true)),
            last_sync_time: Instant::now(),
            realtime_factor_smooth: 1.0,
            last_opt_sync_time: Instant::now(),
            last_vis_sync_time: Instant::now(),
            last_stat_sync_time: Instant::now(),
            /* Model parameter change tracking */
            prev_opt: MjOption::default(),
            prev_vis: MjVisual::default(),
            prev_stat: MjStatistic::default(),
            /* Pending GPU asset re-uploads */
            texture_reupload_pending: BTreeSet::new(),
            mesh_reupload_pending: BTreeSet::new(),
            hfield_reupload_pending: BTreeSet::new(),
            model_reloaded: false,
        };

        shared_state.reload_model(model, max_user_geom);
        // The caller builds its scene, render context, camera and UI caches from the same model,
        // so the first frame has nothing to rebuild.
        shared_state.model_reloaded = false;
        shared_state
    }

    /// Reinitializes all model-dependent internal state.
    /// Called on construction and whenever [`_sync_data`](Self::_sync_data) or
    /// [`sync_model`](Self::sync_model) detects a model change.
    fn reload_model(&mut self, model: &MjModel, max_user_geom: usize) {
        // Build every model-dependent value before the first assignment, so a panic part-way
        // leaves the previous generation whole rather than a mix of two models.
        let mut data_passive = MjData::new(Box::new(model.clone()));
        // Compute kinematic state that the viewer uses (only the state exists on a new MjData).
        data_passive.forward();
        let model_passive = data_passive.model();
        let user_scene = MjvScene::new(model_passive, max_user_geom);
        let state_size = model_passive.state_size(MjtState::mjSTATE_INTEGRATION as u32);
        let mut data_passive_state = vec![0.0; state_size].into_boxed_slice();
        let prev_opt = model_passive.opt().clone();
        let prev_vis = model_passive.vis().clone();
        let prev_stat = model_passive.stat().clone();

        // Read the actual initial state (qpos0 may be non-zero) so that data_passive_state_old
        // matches data_passive_state from the start, preventing a spurious write-back of the
        // default pose to the incoming data on the first sync after a model change.
        data_passive.read_state_into(
            MjtState::mjSTATE_INTEGRATION as u32,
            &mut data_passive_state,
        );

        self.data_passive_state_old = data_passive_state.clone();
        self.data_state_buffer = data_passive_state.clone();
        self.data_passive_state = data_passive_state;
        self.data_passive = data_passive;
        self.user_scene = user_scene;
        self.prev_opt = prev_opt;  // opt, vis and state would be resyced using the three-way-merge.
        self.prev_vis = prev_vis;
        self.prev_stat = prev_stat;
        self.realtime_factor_smooth = 1.0;
        self.pert = MjvPerturb::default();
        // Clear pending re-uploads: the new context will already have the model's
        // GPU resources loaded from scratch.
        self.texture_reupload_pending.clear();
        self.mesh_reupload_pending.clear();
        self.hfield_reupload_pending.clear();
        self.model_reloaded = true;
    }

    /// Checks whether the viewer is still running or is supposed to run.
    pub fn running(&self) -> bool {
        self.running.load(Ordering::Relaxed)
    }

    /// Returns an immutable reference to a user scene for drawing custom visual-only geoms.
    /// Geoms in the user scene are preserved between calls to [`ViewerSharedState::sync_data`],
    /// but a sync that detects a model change discards them.
    pub fn user_scene(&self) -> &MjvScene {
        &self.user_scene
    }

    /// Returns a mutable reference to a user scene for drawing custom visual-only geoms.
    /// Geoms in the user scene are preserved between calls to [`ViewerSharedState::sync_data`],
    /// but a sync that detects a model change discards them.
    pub fn user_scene_mut(&mut self) -> &mut MjvScene {
        &mut self.user_scene
    }

    /// Performs a bidirectional three-way merge of model's `opt`, `vis`, and `stat` parameters
    /// between the viewer's passive model and the incoming model.
    ///
    /// Reloads the internal state when `model` is no longer compatible with the passive model
    /// (see [`MjModel::is_compatible_with_model`]).
    pub fn sync_model(&mut self, model: &mut MjModel) {
        if !self.data_passive.model().is_compatible_with_model(model) {
            // Model changed: reload internal state.
            let max_user_geom = self.user_scene.maxgeom() as usize;
            self.reload_model(model, max_user_geom);
        }

        self.sync_model_opt(model.opt_mut());
        self.sync_model_vis(model.vis_mut());
        self.sync_model_stat(model.stat_mut());
    }

    /// Performs a bidirectional three-way merge of [`MjModel::opt`] between the viewer's
    /// passive model and the provided option struct.
    ///
    /// When `opt` comes from [`MjData::model_opt_mut`], the requirements of that method also apply to
    /// the changes that the user makes in the viewer.
    pub fn sync_model_opt(&mut self, opt: &mut MjOption) {
        // After `cone` changes from elliptic to pyramidal, `mj_contactForce` can read past the contact's
        // old forces until recomputed results are synced. This is a MuJoCo bug.
        ThreeWayMerge::merge(opt, unsafe { self.data_passive.model_opt_mut() }, &mut self.prev_opt);
        self.last_opt_sync_time = Instant::now();
    }

    /// Performs a bidirectional three-way merge of [`MjModel::vis`] between the viewer's
    /// passive model and the provided visual struct.
    pub fn sync_model_vis(&mut self, vis: &mut MjVisual) {
        ThreeWayMerge::merge(vis, self.data_passive.model_vis_mut(), &mut self.prev_vis);
        self.last_vis_sync_time = Instant::now();
    }

    /// Performs a bidirectional three-way merge of [`MjModel::stat`] between the viewer's
    /// passive model and the provided statistic struct.
    pub fn sync_model_stat(&mut self, stat: &mut MjStatistic) {
        ThreeWayMerge::merge(stat, self.data_passive.model_stat_mut(), &mut self.prev_stat);
        self.last_stat_sync_time = Instant::now();
    }

    /// Returns the last time physics options (opt) were synced.
    pub fn last_opt_sync_time(&self) -> Instant {
        self.last_opt_sync_time
    }

    /// Returns the last time visualization options (vis) were synced.
    pub fn last_vis_sync_time(&self) -> Instant {
        self.last_vis_sync_time
    }

    /// Returns the last time statistics (stat) were synced.
    pub fn last_stat_sync_time(&self) -> Instant {
        self.last_stat_sync_time
    }

    /// Tests the asset memory alone: an update below overrides the asset data, and reaches no
    /// `mjData` buffer, so a model that only sizes its data differently still fits.
    fn check_asset_compatible(&self, model: &MjModel) -> Result<(), ViewerError> {
        if !self.data_passive.model().is_asset_compatible_with_model(model) {
            return Err(ViewerError::IncompatibleModel);
        }
        Ok(())
    }

    /// Copies the texture with `texture_id` from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`Viewer::render`] call.
    ///
    /// The upload is processed on the next call to [`Viewer::render`], at which point
    /// the updated texture will be reflected in the scene.
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    /// - [`ViewerError::IndexOutOfBounds`] if `texture_id >= model.ntex()`.
    pub fn update_texture_from(&mut self, model: &MjModel, texture_id: usize) -> Result<(), ViewerError> {
        self.check_asset_compatible(model)?;
        let ntex = model.ntex() as usize;
        if texture_id >= ntex {
            return Err(ViewerError::IndexOutOfBounds { id: texture_id, len: ntex });
        }
        // By-reference textures (tex_adr == -1) are always re-read from files.
        if let Ok(tex_adr) = usize::try_from(model.tex_adr()[texture_id]) {
            let tex_width = model.tex_width()[texture_id] as usize;
            let tex_height = model.tex_height()[texture_id] as usize;
            let tex_nchannel = model.tex_nchannel()[texture_id] as usize;
            let tex_len = tex_width * tex_height * tex_nchannel;
            // SAFETY: the asset memory and the bounds are verified above; tex_len is derived from
            // the texture's own metadata, so the slice cannot exceed the allocation.
            unsafe { self.data_passive.model_mut() }
                .tex_data_mut()[tex_adr..tex_adr + tex_len]
                .copy_from_slice(&model.tex_data()[tex_adr..tex_adr + tex_len]);
        }
        self.texture_reupload_pending.insert(texture_id);
        Ok(())
    }

    /// Copies all textures from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`Viewer::render`] call.
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    pub fn update_textures_from(&mut self, model: &MjModel) -> Result<(), ViewerError> {
        self.check_asset_compatible(model)?;
        // SAFETY: the asset memory is verified above, so the tex_data layouts match exactly.
        unsafe { self.data_passive.model_mut() }
            .tex_data_mut()
            .copy_from_slice(model.tex_data());
        self.texture_reupload_pending.extend(0..model.ntex() as usize);
        Ok(())
    }

    /// Copies the mesh with `mesh_id` from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`Viewer::render`] call.
    ///
    /// All data arrays read by `mjr_uploadMesh` are copied: vertex positions
    /// (`mesh_vert`), per-vertex normals (`mesh_normal`), UV texture coordinates
    /// (`mesh_texcoord`), face-vertex indices (`mesh_face`), face-normal indices
    /// (`mesh_facenormal`), face-texcoord indices (`mesh_facetexcoord`), and convex
    /// hull graph data (`mesh_graph`). The mesh polygons (`mesh_poly*`) are copied too.
    ///
    /// The upload is processed on the next call to [`Viewer::render`], at which point
    /// the updated mesh will be reflected in the scene.
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    /// - [`ViewerError::IndexOutOfBounds`] if `mesh_id >= model.nmesh()`.
    pub fn update_mesh_from(&mut self, model: &MjModel, mesh_id: usize) -> Result<(), ViewerError> {
        self.check_asset_compatible(model)?;
        let nmesh = model.nmesh() as usize;
        if mesh_id >= nmesh {
            return Err(ViewerError::IndexOutOfBounds { id: mesh_id, len: nmesh });
        }
        let vert_adr = model.mesh_vertadr()[mesh_id] as usize;
        let vert_num = model.mesh_vertnum()[mesh_id] as usize;
        let normal_adr = model.mesh_normaladr()[mesh_id] as usize;
        let normal_num = model.mesh_normalnum()[mesh_id] as usize;
        let texcoord_adr = model.mesh_texcoordadr()[mesh_id];
        let texcoord_num = model.mesh_texcoordnum()[mesh_id] as usize;
        let face_adr = model.mesh_faceadr()[mesh_id] as usize;
        let face_num = model.mesh_facenum()[mesh_id] as usize;
        let graph_range = optional_sparse_addr_range(model.mesh_graphadr(), mesh_id, model.mesh_graph().len());
        let polygon_ranges = mesh_polygon_ranges(model, mesh_id);
        // The layout only compares the total numbers of polygons.
        if polygon_ranges != mesh_polygon_ranges(self.data_passive.model(), mesh_id) {
            return Err(ViewerError::IncompatibleModel);
        }
        let [poly, polyvert, polymap] = polygon_ranges;
        let vert = vert_adr..vert_adr + vert_num;
        // SAFETY: no model swap happens here; only mesh values change.
        let passive = unsafe { self.data_passive.model_mut() };
        passive.mesh_normal_mut()[normal_adr..normal_adr + normal_num]
            .copy_from_slice(&model.mesh_normal()[normal_adr..normal_adr + normal_num]);
        if texcoord_adr >= 0 {
            let texcoord_adr = texcoord_adr as usize;
            passive.mesh_texcoord_mut()[texcoord_adr..texcoord_adr + texcoord_num]
                .copy_from_slice(&model.mesh_texcoord()[texcoord_adr..texcoord_adr + texcoord_num]);
        }
        unsafe {
            passive.mesh_vert_mut()[vert_adr..vert_adr + vert_num]
                .copy_from_slice(&model.mesh_vert()[vert_adr..vert_adr + vert_num]);
            passive.mesh_face_mut()[face_adr..face_adr + face_num]
                .copy_from_slice(&model.mesh_face()[face_adr..face_adr + face_num]);
            passive.mesh_facenormal_mut()[face_adr..face_adr + face_num]
                .copy_from_slice(&model.mesh_facenormal()[face_adr..face_adr + face_num]);
            passive.mesh_facetexcoord_mut()[face_adr..face_adr + face_num]
                .copy_from_slice(&model.mesh_facetexcoord()[face_adr..face_adr + face_num]);
            if let Some((graph_adr, mesh_graph_len)) = graph_range {
                passive.mesh_graph_mut()[graph_adr..graph_adr + mesh_graph_len]
                    .copy_from_slice(&model.mesh_graph()[graph_adr..graph_adr + mesh_graph_len]);
            }

            passive.mesh_polynormal_mut()[poly.clone()].copy_from_slice(&model.mesh_polynormal()[poly.clone()]);
            passive.mesh_polyvertadr_mut()[poly.clone()].copy_from_slice(&model.mesh_polyvertadr()[poly.clone()]);
            passive.mesh_polyvertnum_mut()[poly.clone()].copy_from_slice(&model.mesh_polyvertnum()[poly]);
            passive.mesh_polyvert_mut()[polyvert.clone()].copy_from_slice(&model.mesh_polyvert()[polyvert]);
            passive.mesh_polymapadr_mut()[vert.clone()].copy_from_slice(&model.mesh_polymapadr()[vert.clone()]);
            passive.mesh_polymapnum_mut()[vert.clone()].copy_from_slice(&model.mesh_polymapnum()[vert]);
            passive.mesh_polymap_mut()[polymap.clone()].copy_from_slice(&model.mesh_polymap()[polymap]);

            // Ensure that enough space gets allocated, in the event that a large enough mesh was copied in.
            let passive = passive.ffi_mut();
            passive.npolygonmax = passive.npolygonmax.max(model.npolygonmax());
            passive.nmeshdegmax = passive.nmeshdegmax.max(model.nmeshdegmax());
        }
        self.mesh_reupload_pending.insert(mesh_id);
        Ok(())
    }

    /// Copies all meshes from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`Viewer::render`] call.
    ///
    /// All data arrays read by `mjr_uploadMesh` are bulk-copied: vertex positions
    /// (`mesh_vert`), per-vertex normals (`mesh_normal`), UV texture coordinates
    /// (`mesh_texcoord`), face-vertex indices (`mesh_face`), face-normal indices
    /// (`mesh_facenormal`), face-texcoord indices (`mesh_facetexcoord`), and convex
    /// hull graph data (`mesh_graph`). The mesh polygons (`mesh_poly*`) are copied too.
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    pub fn update_meshes_from(&mut self, model: &MjModel) -> Result<(), ViewerError> {
        self.check_asset_compatible(model)?;
        // SAFETY: no model swap happens here; only mesh values change.
        let passive = unsafe { self.data_passive.model_mut() };
        passive.mesh_normal_mut().copy_from_slice(model.mesh_normal());
        passive.mesh_texcoord_mut().copy_from_slice(model.mesh_texcoord());
        unsafe {
            passive.mesh_vert_mut().copy_from_slice(model.mesh_vert());
            passive.mesh_face_mut().copy_from_slice(model.mesh_face());
            passive.mesh_facenormal_mut().copy_from_slice(model.mesh_facenormal());
            passive.mesh_facetexcoord_mut().copy_from_slice(model.mesh_facetexcoord());
            passive.mesh_graph_mut().copy_from_slice(model.mesh_graph());

            passive.mesh_polynum_mut().copy_from_slice(model.mesh_polynum());
            passive.mesh_polyadr_mut().copy_from_slice(model.mesh_polyadr());
            passive.mesh_polynormal_mut().copy_from_slice(model.mesh_polynormal());
            passive.mesh_polyvertadr_mut().copy_from_slice(model.mesh_polyvertadr());
            passive.mesh_polyvertnum_mut().copy_from_slice(model.mesh_polyvertnum());
            passive.mesh_polyvert_mut().copy_from_slice(model.mesh_polyvert());
            passive.mesh_polymapadr_mut().copy_from_slice(model.mesh_polymapadr());
            passive.mesh_polymapnum_mut().copy_from_slice(model.mesh_polymapnum());
            passive.mesh_polymap_mut().copy_from_slice(model.mesh_polymap());

            let passive = passive.ffi_mut();
            passive.npolygonmax = model.npolygonmax();
            passive.nmeshdegmax = model.nmeshdegmax();
        }
        self.mesh_reupload_pending.extend(0..model.nmesh() as usize);
        Ok(())
    }

    /// Copies the heightfield with `hfield_id` from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`Viewer::render`] call.
    ///
    /// The upload is processed on the next call to [`Viewer::render`], at which point
    /// the updated heightfield will be reflected in the scene.
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    /// - [`ViewerError::IndexOutOfBounds`] if `hfield_id >= model.nhfield()`.
    pub fn update_hfield_from(&mut self, model: &MjModel, hfield_id: usize) -> Result<(), ViewerError> {
        self.check_asset_compatible(model)?;
        let nhfield = model.nhfield() as usize;
        if hfield_id >= nhfield {
            return Err(ViewerError::IndexOutOfBounds { id: hfield_id, len: nhfield });
        }
        let hfield_adr = model.hfield_adr()[hfield_id] as usize;
        let hfield_nrow = model.hfield_nrow()[hfield_id] as usize;
        let hfield_ncol = model.hfield_ncol()[hfield_id] as usize;
        let hfield_len = hfield_nrow * hfield_ncol;
        // SAFETY: no model swap happens here; only hfield_data values change.
        unsafe { self.data_passive.model_mut() }
            .hfield_data_mut()[hfield_adr..hfield_adr + hfield_len]
            .copy_from_slice(&model.hfield_data()[hfield_adr..hfield_adr + hfield_len]);
        self.hfield_reupload_pending.insert(hfield_id);
        Ok(())
    }

    /// Copies all heightfields from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`Viewer::render`] call.
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    pub fn update_hfields_from(&mut self, model: &MjModel) -> Result<(), ViewerError> {
        self.check_asset_compatible(model)?;
        // SAFETY: no model swap happens here; only hfield_data values change.
        unsafe { self.data_passive.model_mut() }
            .hfield_data_mut()
            .copy_from_slice(model.hfield_data());
        self.hfield_reupload_pending.extend(0..model.nhfield() as usize);
        Ok(())
    }


    /// Same as [`ViewerSharedState::sync_data`], except it copies the entire [`MjData`]
    /// struct (including large Jacobian and other arrays), not just the state needed for visualization.
    ///
    /// # Panics
    /// Panics if the internal data copy or state merge fails due to an inconsistent model
    /// state (indicates a bug).
    pub fn sync_data_full<M: ModelType>(&mut self, data: &mut MjData<M>) {
        self._sync_data(data, true);
    }

    /// Syncs the viewer's internal passive [`MjData`] with `data`.
    /// Synchronization happens in three steps:
    ///
    /// 1. The viewer checks if any changes have been made to the internal [`MjData`]
    ///    since the last call to this method (since the last sync). Changed elements
    ///    are selectively merged into `data` (elements the viewer did not touch are
    ///    preserved).
    /// 2. `data` is copied into the viewer's internal passive copy
    ///    (visualization fields only; see warning below).
    /// 3. Perturbations are applied to `data` via [`MjvPerturb::apply`], which
    ///    **unconditionally zeroes `xfrc_applied`** before writing any active
    ///    perturbation forces. Any external forces previously set on `data` will be
    ///    cleared.
    ///
    /// Note that users must afterward call [`Viewer::render`] for the scene
    /// to be rendered and the UI to be processed.
    ///
    /// <div class="warning">
    /// The user's data is copied into the viewer's internal passive copy via ``mjv_copyData``,
    /// which skips large computed arrays not required for visualization. In the viewer's passive
    /// copy:
    ///
    /// - the mass and factorization matrices (``crb``, ``M``, ``qLD``, ``qH``, ``qDeriv``,
    ///   ``qLU``) keep the values of the previous copy, because they live in the fixed buffer
    ///   that ``mjv_copyData`` does not overwrite;
    /// - the sparse constraint Jacobian blocks (``efc_J``, ``efc_Y``, ``efc_AR`` and their
    ///   index arrays) are empty, because they live in the arena, which the copy leaves
    ///   unallocated.
    ///
    /// Additionally, because the viewer may write integration state (e.g. ``ctrl``) back
    /// to the user's `data`, any Jacobians or other derived quantities in `data` may be
    /// stale after this call and should be recomputed if needed.
    /// </div>
    ///
    /// # Panics
    /// Panics if the internal data copy or state merge fails due to an inconsistent model
    /// state (indicates a bug).
    pub fn sync_data<M: ModelType>(&mut self, data: &mut MjData<M>) {
        self._sync_data(data, false);
    }

    /// Data sync implementation.
    fn _sync_data<M: ModelType>(&mut self, data: &mut MjData<M>, full_sync: bool) {
        // Recreate internal data and user scene when the model changes
        if !self.data_passive.model().is_compatible_with_model(data.model()) {
            let max_user_geom = self.user_scene.maxgeom() as usize;
            self.reload_model(data.model(), max_user_geom);
        }

        // Update statistics
        let passive_time = self.data_passive.time();
        let active_time = data.time();
        if passive_time > 0.0 && active_time > passive_time {  // time = 0 means data was reset
            let time_elapsed_sim = active_time - passive_time;
            let elapsed_sync = self.last_sync_time.elapsed();
            if !elapsed_sync.is_zero() {
                self.realtime_factor_smooth += REALTIME_FACTOR_SMOOTHING_FACTOR * (
                    time_elapsed_sim / elapsed_sync.as_secs_f64()
                    - self.realtime_factor_smooth
                );
            }
        } else {  // simulation was reset
            self.realtime_factor_smooth = 1.0;
        }

        self.last_sync_time = Instant::now();

        // Sync
        self.data_passive.read_state_into(
            MjtState::mjSTATE_INTEGRATION as u32,
            &mut self.data_passive_state
        );
        if self.data_passive_state != self.data_passive_state_old {
            data.read_state_into(MjtState::mjSTATE_INTEGRATION as u32, &mut self.data_state_buffer);
            for ((new, passive), passive_old) in self.data_state_buffer.iter_mut()
                .zip(&mut self.data_passive_state)
                .zip(&mut self.data_passive_state_old)
            {
                if passive_old.to_bits() != passive.to_bits() {  // bit-to-bit comparison allows NaN to equal true
                    *new = *passive;
                }
            }

            data.set_state(&self.data_state_buffer, MjtState::mjSTATE_INTEGRATION as u32)
                .unwrap();
        }

        if full_sync {
            // Copy everything.
            data.copy_to(&mut self.data_passive)
                .unwrap();
        } else {
            // Copy only visually-required information to the internal passive data.
            data.copy_visual_to(&mut self.data_passive)
                .unwrap();
        }

        // Make both saved states the same.
        // If any modification is made through the viewer
        // between syncs, then the above if block will trigger a transfer.
        self.data_passive.read_state_into(  // read to match the synced passive MjData
            MjtState::mjSTATE_INTEGRATION as u32,
            &mut self.data_passive_state
        );
        self.data_passive_state_old.copy_from_slice(&self.data_passive_state);

        // Apply perturbations
        self.pert.apply(data);
    }
}


/// A Rust-native implementation of the MuJoCo viewer. To conform to Rust's safety rules,
/// the viewer doesn't store a mutable reference to the [`MjData`] struct, but it instead
/// accepts it as a parameter in its methods.
/// 
/// The [`Viewer::sync_data`] method must be called to sync the state of [`Viewer`] and [`MjData`].
/// 
/// Only one viewer can be created per process, even when the previous one was dropped.
/// However, one viewer allows model switching (automatic in [`Viewer::sync_data`]).
///
/// # Shortcuts
/// Main keyboard and mouse shortcuts can be viewed by pressing `F1`.
/// Additionally, some visualization toggles are included, but not displayed
/// in the `F1` help menu:
/// - C: camera,
/// - U: actuator,
/// - J: joint,
/// - M: center of mass,
/// - H: convex hull,
/// - Z: light,
/// - T: transparent,
/// - I: inertia,
/// - E: constraint.
/// 
/// With the `viewer-ui` feature, `X` toggles the side UI panel. The side panel also closes and
/// opens by a drag of its inner edge to and from the screen edge.
///
/// # Panics
/// Panics when initialized outside the main thread.
#[derive(Debug)]
pub struct Viewer {
    /* MuJoCo rendering */
    scene: MjvScene,
    context: MjrContext,
    camera: MjvCamera,

    /* Other MuJoCo related */
    opt: MjvOption,

    /* Internal state */
    last_x: f64,
    last_y: f64,
    last_bnt_press_time: Instant,
    rect_view: MjrRectangle,
    rect_full: MjrRectangle,
    fps_timer: Instant,
    fps_smooth: f64,

    /* User interface */
    // Must drop before the window and the event loop, whose display egui can still use,
    // otherwise the viewer segment-faults upon exit.
    #[cfg(feature = "viewer-ui")]
    ui: ui::ViewerUI,

    /* OpenGL */
    adapter: RenderBase,
    event_loop: EventLoop<()>,
    modifiers: Modifiers,
    buttons_pressed: ButtonsPressed,
    raw_cursor_position: (f64, f64),

    /* External interaction */
    shared_state: Arc<Mutex<ViewerSharedState>>,
    /// Shared atomic flag cloned from [`ViewerSharedState::running`].
    /// Allows [`Viewer::running`] to read the flag without locking the mutex on every call
    /// (the user's sim loop polls this on every iteration).
    running_flag: Arc<AtomicBool>,

    status: ViewerStatusBit,

    /// Cached number of MJCF-defined cameras (`model.ncam`).
    /// Updated in [`update_scene`](Self::update_scene) whenever the model changes.
    /// Avoids locking `shared_state` just to read this integer in [`cycle_camera`](Self::cycle_camera).
    ncam: MjtSize,

    /// Pending screenshot request. [`Some`] with `(viewport_only, depth)` flags when a
    /// screenshot is queued; [`None`] otherwise.
    screenshot_pending: Option<(bool, bool)>,

    /// Proxy for controlling OpenGL directly.
    #[cfg(feature = "viewer-ui")]
    gl: Arc<egui_glow::glow::Context>,
}

impl Viewer {
    /// Launches the MuJoCo viewer. A [`Result`] struct is returned that either contains
    /// [`Viewer`] or a [`ViewerError`]. The `max_user_geom` parameter
    /// defines how much space will be allocated for additional, user-defined visual-only geoms.
    /// It can thus be set to 0 if no additional geoms will be drawn by the user.
    ///
    /// Note that the use of [`ViewerBuilder`] is preferred, because it is more flexible.
    /// Call [`Viewer::builder`] to create a [`ViewerBuilder`] instance.
    /// # Returns
    /// On success, returns [`Ok`] variant containing the [`Viewer`].
    /// # Errors
    /// - [`ViewerError::EventLoopError`] if the event loop fails to initialize.
    /// - [`ViewerError::GlInitFailed`] if OpenGL / window initialization fails.
    /// - [`ViewerError::GlutinError`] if a glutin operation fails.
    /// - [`ViewerError::PainterInitError`] if the UI painter fails to initialize
    ///   (feature `viewer-ui`).
    /// # Panics
    /// Panics if the GL display reports no usable configuration.
    pub fn launch_passive(model: &MjModel, max_user_geom: usize) -> Result<Self, ViewerError> {
        ViewerBuilder::new()
            .max_user_geoms(max_user_geom)
            .build_passive(model)
    }

    /// A shortcut for creating an instance of [`ViewerBuilder`].
    /// The builder can be used to build the viewer after configuring it.
    /// It allows better configuration than [`Viewer::launch_passive`], which
    /// is fixed to achieve backward compatibility.
    pub fn builder() -> ViewerBuilder {
        ViewerBuilder::new()
    }

    /// Checks whether the viewer is still running.
    pub fn running(&self) -> bool {
        self.running_flag.load(Ordering::Relaxed)
    }

    /// Returns a reference to the shared state [`ViewerSharedState`].
    /// This struct can be used to sync the state of the viewer with
    /// the simulation, possibly running in another thread.
    pub fn state(&self) -> &Arc<Mutex<ViewerSharedState>> {
        &self.shared_state
    }

    /// Acquires a Mutex lock on the [`Viewer`]'s shared state ([`Viewer::state`]).
    /// The acquired lock is passed to the function/closure `fun`.
    ///
    /// # Errors
    /// Returns [`PoisonError`] if the mutex holding the shared state has panicked, thus poisoning
    /// the lock.
    ///
    /// # Example
    /// ```no_run
    /// # use mujoco_rs::wrappers::mj_model::MjtGeom;
    /// # use mujoco_rs::viewer::Viewer;
    /// # use mujoco_rs::prelude::*;
    /// # let model = MjModel::from_xml_string("<mujoco/>").unwrap();
    /// let mut viewer = Viewer::builder().max_user_geoms(1)
    ///     .build_passive(&model).unwrap();
    /// viewer.with_state_lock(|mut lock| {
    ///     let scene = lock.user_scene_mut();
    ///     // SAFETY: the geom keeps the material, texture and object ids that `create_geom` sets to none.
    ///     unsafe {
    ///         scene.create_geom(MjtGeom::mjGEOM_BOX, Some([1.0, 1.0, 1.0]), Some([0.0, 0.0, 0.0]), None, None);
    ///     }
    /// }).unwrap();
    /// ```
    pub fn with_state_lock<F, R>(&self, fun: F) -> Result<R, PoisonError<MutexGuard<'_, ViewerSharedState>>>
        where F: FnOnce(MutexGuard<ViewerSharedState>) -> R
    {
        Ok(fun(self.shared_state.lock()?))
    }

    /// Adds a user-defined UI callback for custom widgets in the viewer's UI.
    /// The callback receives the root [`egui::Ui`], which creates custom windows, panels or
    /// other UI elements, and the viewer's [`ViewerSharedState`] (An [`Arc`] `<`[`Mutex`]`>` of it),
    /// which the callback locks only when it needs the state.
    ///
    /// # Note
    /// If you need the shared-state of the viewer, keep the lock short, because a simulation thread
    /// that calls [`Viewer::sync_data`] waits for the same [`Mutex`].
    ///
    /// # Model swaps
    /// Callbacks run inside [`Viewer::render`]. A sync on another
    /// thread through [`ViewerSharedState::sync_data`] with `data`'s [`MjData::model`] being a different
    /// model than the model used to create the viewer, or through [`ViewerSharedState::sync_model`],
    /// can cause the contents of [`ViewerSharedState`]'s (the `state` parameter) to change when it isn't locked.
    ///
    /// If you rely on the shared state to stay the same during the callback, either:
    /// - don't swap the model without reopening the viewer or
    /// - lock the shared-state throughout entire callback (but be careful to not create deadlocks) or
    /// - check the model against the expected model with [`MjModel::is_compatible_with_model`].
    ///
    /// # Example
    /// ```no_run
    /// # use mujoco_rs::prelude::*;
    /// # use mujoco_rs::viewer::Viewer;
    /// # let model = MjModel::from_xml_string("<mujoco/>").unwrap();
    /// # let mut viewer = Viewer::launch_passive(&model, 0).unwrap();
    /// viewer.add_ui_callback(|ui, state| {
    ///     use mujoco_rs::viewer::egui;
    ///     egui::Window::new("Custom controls")
    ///         .scroll(true)
    ///         .show(ui, |ui| {
    ///             ui.label(format!("running: {}", state.lock().unwrap().running()));
    ///         });
    /// });
    /// ```
    #[cfg(feature = "viewer-ui")]
    pub fn add_ui_callback<F>(&mut self, callback: F)
    where
        F: FnMut(&mut egui::Ui, &Arc<Mutex<ViewerSharedState>>) + 'static
    {
        self.ui.add_ui_callback(callback);
    }

    /// Same as [`Viewer::sync_data`], except it copies the entire [`MjData`]
    /// struct (including large Jacobian and other arrays), not just the state needed for visualization.
    /// This is a proxy to [`ViewerSharedState::sync_data_full`].
    ///
    /// # Panics
    /// Panics if the internal data copy or state merge fails due to an inconsistent model
    /// state (indicates a bug).
    pub fn sync_data_full<M: ModelType>(&mut self, data: &mut MjData<M>) {
        self.shared_state.lock_unpoison().sync_data_full(data);
    }

    /// Syncs the state of viewer's internal [`MjData`] with `data`.
    /// This is a proxy to [`ViewerSharedState::sync_data`].
    ///
    /// Any changes made to the internal [`MjData`] in between syncs
    /// get selectively merged back into `data` before the copy.
    /// Perturbations are applied to `data` **after** the sync, which
    /// **unconditionally zeroes `xfrc_applied`** (see
    /// [`ViewerSharedState::sync_data`] for details).
    /// 
    /// Note that users must afterward call [`Viewer::render`] for the scene
    /// to be rendered and the UI to be processed.
    /// 
    /// <div class="warning">
    /// The user's data is copied into the viewer's internal passive copy via ``mjv_copyData``,
    /// which skips large computed arrays not required for visualization. In the viewer's passive
    /// copy:
    ///
    /// - the mass and factorization matrices (``crb``, ``M``, ``qLD``, ``qH``, ``qDeriv``,
    ///   ``qLU``) keep the values of the previous copy, because they live in the fixed buffer
    ///   that ``mjv_copyData`` does not overwrite;
    /// - the sparse constraint Jacobian blocks (``efc_J``, ``efc_Y``, ``efc_AR`` and their
    ///   index arrays) are empty, because they live in the arena, which the copy leaves
    ///   unallocated.
    ///
    /// Additionally, because the viewer may write integration state (e.g. ``ctrl``) back
    /// to the user's `data`, any Jacobians or other derived quantities in `data` may be
    /// stale after this call and should be recomputed if needed.
    /// </div>
    ///
    /// # Panics
    /// Panics if the internal data copy or state merge fails due to an inconsistent model
    /// state (indicates a bug).
    ///
    /// # Example
    /// ```no_run
    /// # use mujoco_rs::prelude::*;
    /// # use mujoco_rs::viewer::Viewer;
    /// # let model = MjModel::from_xml("/path/scene.xml").unwrap();
    /// # let mut viewer = Viewer::builder().build_passive(&model).unwrap();
    /// # let mut data = MjData::new(&model);
    /// viewer.sync_data(&mut data);  // sync the data
    /// viewer.render().unwrap();  // render the scene and process the user interface
    /// ```
    pub fn sync_data<M: ModelType>(&mut self, data: &mut MjData<M>) {
        self.shared_state.lock_unpoison().sync_data(data);
    }

    /// Performs a bidirectional three-way merge of model parameters between the
    /// viewer's passive model and the incoming model.
    /// This is a proxy to [`ViewerSharedState::sync_model`].
    ///
    /// Detects model changes with [`MjModel::is_compatible_with_model`] and reloads internal state if needed.
    /// After a reload, the passive model mirrors the incoming model's defaults, so the
    /// first merge is effectively a no-op. On subsequent calls, viewer UI changes and
    /// simulation-side changes are merged bidirectionally.
    pub fn sync_model(&mut self, model: &mut MjModel) {
        self.shared_state.lock_unpoison().sync_model(model);
    }

    /// Performs a bidirectional three-way merge of [`MjModel::opt`] between the viewer's
    /// passive model and the provided option struct.
    /// This is a proxy to [`ViewerSharedState::sync_model_opt`].
    ///
    /// When `opt` comes from [`MjData::model_opt_mut`], the requirements of that method also apply to
    /// the changes that the user makes in the viewer.
    pub fn sync_model_opt(&mut self, opt: &mut MjOption) {
        self.shared_state.lock_unpoison().sync_model_opt(opt);
    }

    /// Performs a bidirectional three-way merge of [`MjModel::vis`] between the viewer's
    /// passive model and the provided visual struct.
    /// This is a proxy to [`ViewerSharedState::sync_model_vis`].
    ///
    /// This allows updating visualization options without requiring `unsafe` access via
    /// [`MjData::model_mut`] or manipulating the viewer's shared state directly.
    pub fn sync_model_vis(&mut self, vis: &mut MjVisual) {
        self.shared_state.lock_unpoison().sync_model_vis(vis);
    }

    /// Performs a bidirectional three-way merge of [`MjModel::stat`] between the viewer's
    /// passive model and the provided statistic struct.
    /// This is a proxy to [`ViewerSharedState::sync_model_stat`].
    ///
    /// This allows updating model statistics without requiring `unsafe` access via
    /// [`MjData::model_mut`] or manipulating the viewer's shared state directly.
    pub fn sync_model_stat(&mut self, stat: &mut MjStatistic) {
        self.shared_state.lock_unpoison().sync_model_stat(stat);
    }

    /// Copies the texture with `texture_id` from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`render`](Self::render) call.
    ///
    /// This is a proxy to [`ViewerSharedState::update_texture_from`].
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    /// - [`ViewerError::IndexOutOfBounds`] if `texture_id >= model.ntex()`.
    pub fn update_texture_from(&mut self, model: &MjModel, texture_id: usize) -> Result<(), ViewerError> {
        self.shared_state.lock_unpoison().update_texture_from(model, texture_id)
    }

    /// Copies all textures from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`render`](Self::render) call.
    ///
    /// This is a proxy to [`ViewerSharedState::update_textures_from`].
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    pub fn update_textures_from(&mut self, model: &MjModel) -> Result<(), ViewerError> {
        self.shared_state.lock_unpoison().update_textures_from(model)
    }

    /// Copies the mesh with `mesh_id` from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`render`](Self::render) call.
    ///
    /// This is a proxy to [`ViewerSharedState::update_mesh_from`].
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    /// - [`ViewerError::IndexOutOfBounds`] if `mesh_id >= model.nmesh()`.
    pub fn update_mesh_from(&mut self, model: &MjModel, mesh_id: usize) -> Result<(), ViewerError> {
        self.shared_state.lock_unpoison().update_mesh_from(model, mesh_id)
    }

    /// Copies all meshes from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`render`](Self::render) call.
    ///
    /// This is a proxy to [`ViewerSharedState::update_meshes_from`].
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    pub fn update_meshes_from(&mut self, model: &MjModel) -> Result<(), ViewerError> {
        self.shared_state.lock_unpoison().update_meshes_from(model)
    }

    /// Copies the heightfield with `hfield_id` from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`render`](Self::render) call.
    ///
    /// This is a proxy to [`ViewerSharedState::update_hfield_from`].
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    /// - [`ViewerError::IndexOutOfBounds`] if `hfield_id >= model.nhfield()`.
    pub fn update_hfield_from(&mut self, model: &MjModel, hfield_id: usize) -> Result<(), ViewerError> {
        self.shared_state.lock_unpoison().update_hfield_from(model, hfield_id)
    }

    /// Copies all heightfields from `model` into the viewer's internal passive model
    /// and schedules a GPU re-upload for the next [`render`](Self::render) call.
    ///
    /// This is a proxy to [`ViewerSharedState::update_hfields_from`].
    ///
    /// # Errors
    /// - [`ViewerError::IncompatibleModel`] if `model` is not compatible with the viewer's passive model.
    pub fn update_hfields_from(&mut self, model: &MjModel) -> Result<(), ViewerError> {
        self.shared_state.lock_unpoison().update_hfields_from(model)
    }


    /// Processes the UI (when enabled), processes events, draws the scene
    /// and swaps buffers in OpenGL.
    ///
    /// # Errors
    /// - [`ViewerError::GlutinError`] if the OpenGL context cannot be made current or the buffer swap fails.
    /// - [`ViewerError::SceneError`] if synchronizing user scene geoms fails (e.g. the scene is
    ///   full).
    /// - [`ViewerError::ContextError`] if reading pixels for a pending screenshot fails.
    pub fn render(&mut self) -> Result<(), ViewerError> {
        let RenderBaseGlState {
            gl_context,
            gl_surface,
            ..
        } = self.adapter.state.as_ref().unwrap();

        // Make sure everything is done on the viewer's window
        gl_context.make_current(gl_surface)?;

        // Configure OpenGL to the expected settings by MuJoCo.
        #[cfg(feature = "viewer-ui")]
        self.init_mujoco_gl();

        // Read the screen size
        self.update_rectangles(self.adapter.state.as_ref().unwrap().window.inner_size().into());

        // Process mouse and keyboard events
        self.process_events();

        // Build the user menu and process its internal events.
        #[cfg(feature = "viewer-ui")]
        self.process_user_ui()?;

        // Update the scene from data and render
        self.update_scene()?;

        // Viewport-only screenshot: capture the centered scene before the UI
        // panel is drawn on top (the scene is rendered to rect_full, so it
        // fills the entire window).
        if let Some((true, _)) = self.screenshot_pending {
            let (_, depth) = self.screenshot_pending.take().unwrap();
            self.capture_screenshot(depth)?;
        }

        // Update the user menu state and overlays
        self.update_menus();

        // Draw the user UI.
        #[cfg(feature = "viewer-ui")]
        self.ui.paint();

        // Full-window screenshot: capture after all rendering (UI + overlays).
        if let Some((false, _)) = self.screenshot_pending {
            let (_, depth) = self.screenshot_pending.take().unwrap();
            self.capture_screenshot(depth)?;
        }

        // Flush to the GPU
        self.swap_buffers()
    }

    /// Requests a close of the viewer. This can go one of two ways, depending on whether the viewer has been compiled
    /// with the 'viewer-ui' feature enabled.
    ///
    /// If the said feature **is enabled**, it will show a confirmation modal to
    /// the user.
    ///
    /// If the said feature **is not enabled**, the viewer will close as soon as possible, thus this method
    /// will behave identically to [`Viewer::force_close`].
    pub fn request_close(&mut self) {
        cfg_select! {
            feature = "viewer-ui" => {
                if self.ui.request_close() {
                    self.force_close();  // The exit modal was already open -> another request is a confirmation.
                }
            }
            _ => { self.force_close(); }
        }
    }

    /// Instructs the viewer to close as soon as possible, without showing any potential exit confirmation.
    pub fn force_close(&self) {
        self.running_flag.store(false, Ordering::Relaxed);
    }

    /// Prepares MuJoCo OpenGL for rendering in MuJoCo 3D mode.
    #[cfg(feature = "viewer-ui")]
    fn init_mujoco_gl(&self) {
        let gl = &self.gl;
        // SAFETY: the GL context is current.
        unsafe {
            // Disable shaders
            gl.use_program(None);

            // Unbind buffers
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
        }
    }

    /// Perform OpenGL buffer swap.
    fn swap_buffers(&self) -> Result<(), ViewerError> {
        let RenderBaseGlState {
            gl_context,
            gl_surface,
            ..
        } = self.adapter.state.as_ref().unwrap();

        // Swap OpenGL buffers (render to screen)
        gl_surface.swap_buffers(gl_context).map_err(ViewerError::GlutinError)
    }

    /// Captures the current framebuffer contents as a PNG screenshot.
    /// Always reads from [`rect_full`](Self::rect_full) (the entire window).
    /// The caller controls what is visible by choosing *when* to call this
    /// method in the render pipeline. When `depth` is `true`, a 16-bit
    /// grayscale depth image is saved instead of an RGB image.
    ///
    /// # Errors
    /// Returns [`ViewerError::ContextError`] if reading pixels from the framebuffer fails.
    fn capture_screenshot(&self, depth: bool) -> Result<(), ViewerError> {
        let rect = &self.rect_full;

        let w = rect.width as usize;
        let h = rect.height as usize;
        if w == 0 || h == 0 {
            return Ok(());
        }

        // Generate a timestamped filename.
        let timestamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_millis();

        if depth {
            let mut depth_buf = vec![0.0f32; w * h];
            self.context.read_pixels(None, Some(&mut depth_buf), rect)
                .map_err(ViewerError::ContextError)?;

            // OpenGL reads bottom-up; flip for top-down PNG row order.
            flip_image_vertically(&mut depth_buf, h, w);

            // Linearize raw OpenGL depth into metric distance.
            let (map, stat) = {
                let lock = self.shared_state.lock_unpoison();
                let model = lock.data_passive.model();
                (model.vis().map.clone(), model.stat().clone())
            };
            let extent = stat.extent as f32;
            let near = map.znear * extent;
            let far = map.zfar * extent;
            for value in &mut depth_buf {
                *value = near / (1.0 - *value * (1.0 - near / far));
            }

            // Normalize to 16-bit range.
            let max = depth_buf.iter().cloned().fold(f32::NEG_INFINITY, f32::max);
            let min = depth_buf.iter().cloned().fold(f32::INFINITY, f32::min);
            let scale = u16::MAX as f32;
            let range = max - min;
            let encoded: Box<[u8]> = depth_buf
                .iter()
                .flat_map(|&x| {
                    let norm = if range > 0.0 { (x - min) / range } else { 0.0 };
                    ((norm * scale).clamp(0.0, scale) as u16).to_be_bytes()
                })
                .collect();

            let path = format!("screenshot_{timestamp}_depth.png");
            if let Err(e) = write_png(
                &path, &encoded, w as u32, h as u32,
                png::ColorType::Grayscale, png::BitDepth::Sixteen, png::Compression::High
            ) {
                error!("depth screenshot failed: {e}");
            } else {
                info!("depth screenshot saved to {path} (min={min:.4}, max={max:.4})");
            }
        } else {
            let mut rgb = vec![0u8; w * h * 3];
            self.context.read_pixels(Some(&mut rgb), None, rect)
                .map_err(ViewerError::ContextError)?;

            // OpenGL reads bottom-up; flip for top-down PNG row order.
            flip_image_vertically(&mut rgb, h, w * 3);

            let path = format!("screenshot_{timestamp}.png");
            if let Err(e) = write_png(
                &path, &rgb, w as u32, h as u32,
                png::ColorType::Rgb, png::BitDepth::Eight, png::Compression::High
            ) {
                error!("screenshot failed: {e}");
            } else {
                info!("screenshot saved to {path}");
            }
        }
        Ok(())
    }

    fn update_smooth_fps(&mut self) {
        let elapsed = self.fps_timer.elapsed();

        let fps = if elapsed.is_zero() {
            self.fps_smooth
        } else {
            1.0 / elapsed.as_secs_f64()
        };

        self.fps_timer = Instant::now();
        self.fps_smooth += FPS_SMOOTHING_FACTOR * (fps - self.fps_smooth);
    }

    /// Creates the render context for the window surface `gl_surface`.
    ///
    /// # Safety
    /// The OpenGL context of `gl_surface` must be current.
    unsafe fn make_render_context(
        model: &MjModel, gl_surface: &Surface<WindowSurface>, display_scale: f64
    ) -> MjrContext
    {
        // SAFETY: the caller guarantees the current OpenGL context.
        let mut context = unsafe { MjrContext::new(model) };

        context.change_font(high_dpi_font_size(display_scale));
        context.set_window_doublebuffer(!gl_surface.is_single_buffered());
        context
    }

    /// Updates the scene and draws it to the display.
    fn update_scene(&mut self) -> Result<(), ViewerError> {
        {
            let mut lock = self.shared_state.lock_unpoison();
            let ViewerSharedState {
                data_passive, pert, user_scene,
                texture_reupload_pending, mesh_reupload_pending,
                hfield_reupload_pending, model_reloaded, ..
            } = lock.deref_mut();

            // Recreate scene when the model changes
            if *model_reloaded {
                debug!("the model changed, rebuilding the viewer scene and the render context");
                let new_model = data_passive.model();
                let ngeom = new_model.ffi().ngeom as usize;
                let max_user_geom = user_scene.maxgeom() as usize;
                self.scene = MjvScene::new(
                    new_model,
                    ngeom + max_user_geom + EXTRA_SCENE_GEOM_SPACE
                );

                // Reset to a free camera: a tracking or fixed camera may reference a body
                // or camera ID that does not exist in the new model.
                self.camera = MjvCamera::new_free(new_model);
                // Recreate the rendering context so that GPU resources (textures,
                // meshes, heightfields, skins) match the new model.
                let RenderBaseGlState {
                    gl_surface,
                    window, ..
                } = self.adapter.state.as_ref().unwrap();
                // SAFETY: the GL context was made current in render() before this call.
                self.context = unsafe {
                    Self::make_render_context(new_model, gl_surface, window.scale_factor())
                };
                self.ncam = new_model.ffi().ncam;

                #[cfg(feature = "viewer-ui")]
                self.ui.reset_to_model(new_model);

                // reload_model already cleared the pending re-upload sets.

                // The scene has been recreated after a model has been changed.
                // Thus, the scene is now permitted to be used again.
                *model_reloaded = false;
            }

            // Update and render the scene from the MjData state
            self.scene.update(data_passive, &self.opt, pert, &mut self.camera);

            // Upload pending assets.
            for id in std::mem::take(texture_reupload_pending) {
                self.context.upload_texture(data_passive.model(), id)?;
            }
            for id in std::mem::take(mesh_reupload_pending) {
                self.context.upload_mesh(data_passive.model(), id)?;
            }
            for id in std::mem::take(hfield_reupload_pending) {
                self.context.upload_hfield(data_passive.model(), id)?;
            }

            // Draw geoms drawn through the user scene.
            sync_geoms(user_scene, &mut self.scene)?;
        }
        self.scene.render(&self.rect_full, &self.context);
        Ok(())
    }

    /// Draws the user menu
    fn update_menus(&mut self) {
        let rectangle_from_ui = self.rect_view;
        let rectangle_full = self.rect_full;

        // Overlay section
        if self.status.contains(ViewerStatusBit::HELP) {  // Help
            self.context.overlay(
                MjtFont::mjFONT_NORMAL, MjtGridPos::mjGRID_TOPLEFT,
                rectangle_from_ui,
                HELP_MENU_TITLES,
                Some(HELP_MENU_VALUES)
            ).unwrap();
        }

        // Read later-required information and then drop the mutex lock
        let (
            time,
            memory_pct,
            mut total_memory,
            realtime_factor
        ) = {
            let state_lock = self.shared_state.lock_unpoison();
            let data_lock = &state_lock.data_passive;
            let memory_total = data_lock.narena().max(1) as f64;
            (
                data_lock.time(),
                100.0 * data_lock.maxuse_arena() as f64 / memory_total, memory_total,
                state_lock.realtime_factor_smooth
            )
        };

        if self.status.contains(ViewerStatusBit::INFO) {  // Info
            self.update_smooth_fps();

            // Overlay headers
            let headers = concat!(
                "FPS\n",
                "Time\n",
                "Memory\n",
                "Realtime factor"
            );

            // Calculate the amount of memory used and represent with SI units.
            let mut memory_unit = ' ';
            if total_memory > 1e6 {
                total_memory /= 1e6;
                memory_unit = 'M';
            } else if total_memory > 1e3 {
                total_memory /= 1e3;
                memory_unit = 'k';
            }

            // Format values of the overlay.
            let values = format!(
                concat!(
                    "{:.1}\n",
                    "{:.1}\n",
                    "{:.1} % out of {:.1} {}\n",
                    "{:.1} %"
                ),
                self.fps_smooth,
                time,
                memory_pct, total_memory, memory_unit,
                realtime_factor * 100.0
            );

            self.context.overlay(
                MjtFont::mjFONT_NORMAL,
                MjtGridPos::mjGRID_BOTTOMLEFT,
                rectangle_from_ui,
                headers,
                Some(&values)
            ).unwrap();
        }

        // Check for slowdowns
        if self.status.contains(ViewerStatusBit::WARN_REALTIME)
            && (realtime_factor - 1.0).abs() > REALTIME_FACTOR_DISPLAY_THRESHOLD
        {
            self.context.overlay(
                MjtFont::mjFONT_BIG,
                MjtGridPos::mjGRID_BOTTOMRIGHT,
                rectangle_full,
                &format!("Realtime factor: {:.1} %", realtime_factor * 100.0),
                None
            ).unwrap();
        }
    }

    /// Gains scoped access to [`egui::Context`], which is part of the UI,
    /// for dealing with custom initialization (e.g., loading in images).
    #[cfg(feature = "viewer-ui")]
    pub fn with_ui_egui_ctx<F>(&mut self, once_fn: F)
        where F: FnOnce(&egui::Context)
    {
        self.ui.with_egui_ctx(once_fn);
    }

    /// Builds the user UI and processes its internally raised events.
    #[cfg(feature = "viewer-ui")]
    fn process_user_ui(&mut self) -> Result<(), ViewerError> {
        use crate::viewer::ui::UiEvent;
        let RenderBaseGlState {window,
            gl_context,
            gl_surface
        } = &self.adapter.state.as_ref().unwrap();

        let inner_size = window.inner_size();
        let left = self.ui.process(
            window, &mut self.status,
            &mut self.scene, &mut self.opt,
            &mut self.camera, &self.shared_state, &self.running_flag
        );

        // Make context current again after user's custom UI callbacks possibly changing the current context.
        gl_context.make_current(gl_surface).map_err(ViewerError::GlutinError)?;

        // Adjust the viewport so MuJoCo doesn't draw over the UI
        self.rect_view.left = left as i32;
        self.rect_view.width = inner_size.width as i32;

        // Process events made in the user UI
        while let Some(event) = self.ui.drain_events() {
            use UiEvent::*;
            match event {
                Close => self.request_close(),
                Fullscreen => self.toggle_full_screen(),
                ResetSimulation => {
                    let mut lock = self.shared_state.lock_unpoison();
                    lock.data_passive.reset();
                    lock.data_passive.forward();
                },
                AlignCamera => {
                    self.camera = MjvCamera::new_free(self.shared_state.lock_unpoison().data_passive.model());
                },
                VSyncToggle => {
                    self.update_vsync();
                },
                Screenshot { viewport_only, depth } => {
                    self.screenshot_pending = Some((viewport_only, depth));
                }
            }
        }

        Ok(())
    }

    /// Reads the state of requested vsync setting and makes appropriate calls to [`glutin`].
    fn update_vsync(&mut self) {
        let RenderBaseGlState {
            gl_surface, gl_context, ..
        } = &self.adapter.state.as_ref().unwrap();

        if self.status.contains(ViewerStatusBit::VSYNC) {
            if let Err(e) = gl_surface.set_swap_interval(
                gl_context, glutin::surface::SwapInterval::Wait(NonZero::<u32>::MIN)
            ) {
                warn!("failed to enable vsync: {e}");
                self.status.set(ViewerStatusBit::VSYNC, false);
            }
        } else {
            if let Err(e) = gl_surface.set_swap_interval(
                gl_context, glutin::surface::SwapInterval::DontWait
            ) {
                warn!("failed to disable vsync: {e}");
                self.status.set(ViewerStatusBit::VSYNC, true);
            }
        }
    }

    /// Updates the dimensions of the rectangles defining the dimensions of
    /// the user interface, as well as the actual scene viewer.
    fn update_rectangles(&mut self, viewport_size: (i32, i32)) {
        // The scene (middle) rectangle
        self.rect_view.width = viewport_size.0;
        self.rect_view.height = viewport_size.1;

        self.rect_full.width = viewport_size.0;
        self.rect_full.height = viewport_size.1;
    }

    /// Processes user input events.
    fn process_events(&mut self) {
        self.event_loop.pump_app_events(Some(Duration::ZERO), &mut self.adapter);
        while let Some(window_event) = self.adapter.queue.pop_front() {
            #[cfg(feature = "viewer-ui")]
            {
                let window: &winit::window::Window = &self.adapter.state.as_ref().unwrap().window;
                self.ui.handle_events(window, &window_event);

                // Block viewer event handling whenever the event is already handled by the UI in egui.
                if let WindowEvent::KeyboardInput { event, .. } = &window_event
                    && (self.ui.is_focused()
                        || event.physical_key == PhysicalKey::Code(KeyCode::Escape) && self.ui.is_modal_open())
                {
                    continue;
                }
            }

            match window_event {
                WindowEvent::ModifiersChanged(modifiers) => self.modifiers = modifiers,
                WindowEvent::ScaleFactorChanged { scale_factor, .. } => {
                    self.context.change_font(high_dpi_font_size(scale_factor));
                }
                WindowEvent::MouseInput {state, button, .. } => {
                    let is_pressed = state == ElementState::Pressed;
                    
                    #[cfg(feature = "viewer-ui")]
                    if is_pressed {
                        // A press outside the UI windows (scene or side panel) takes the
                        // selection away from them.
                        if !self.ui.is_window_covered() {
                            self.ui.deselect_windows();
                        }

                        if self.ui.is_covered() {
                            continue;
                        }
                    }

                    let index = match button {
                        MouseButton::Left => {
                            self.process_left_click(state);
                            ButtonsPressed::LEFT
                        },
                        MouseButton::Middle => ButtonsPressed::MIDDLE,
                        MouseButton::Right => ButtonsPressed::RIGHT,
                        _ => continue
                    };

                    self.buttons_pressed.set(index, is_pressed);
                }

                WindowEvent::CursorMoved { position, .. } => {
                    let PhysicalPosition { x, y } = position;

                    // The UI might not be detected as covered as dragging can happen slightly outside
                    // of a (popup) window. This might seem like an ad-hoc solution, but is at the time the
                    // shortest and most efficient one.
                    #[cfg(feature = "viewer-ui")]
                    if self.ui.is_dragged() {
                        continue;
                    }

                    self.process_cursor_pos(x, y);
                }

                // Request a close on Ctrl+Q (or open exit modal under `viewer-ui` feature enabled).
                WindowEvent::KeyboardInput {
                    event: KeyEvent {
                        physical_key: PhysicalKey::Code(KeyCode::KeyQ),
                        state: ElementState::Pressed, ..
                    }, ..
                } if self.modifiers.state().control_key()  => {
                    self.request_close();
                }

                // Request a close on window close (or open exit modal under `viewer-ui` feature enabled).
                WindowEvent::CloseRequested => {
                    self.request_close();
                }

                // Free the camera from tracking.
                WindowEvent::KeyboardInput {
                    event: KeyEvent {
                        physical_key: PhysicalKey::Code(KeyCode::Escape),
                        state: ElementState::Pressed, ..
                    }, ..
                } => {
                    self.camera.free();
                }

                // Toggle help menu
                WindowEvent::KeyboardInput {
                    event: KeyEvent {
                        physical_key: PhysicalKey::Code(KeyCode::F1),
                        state: ElementState::Pressed, ..
                    }, ..
                } => {
                    self.status.toggle(ViewerStatusBit::HELP);
                }

                 // Toggle info menu
                WindowEvent::KeyboardInput {
                    event: KeyEvent {
                        physical_key: PhysicalKey::Code(KeyCode::F2),
                        state: ElementState::Pressed, ..
                    }, ..
                } => {
                    self.status.toggle(ViewerStatusBit::INFO);
                }

                // Toggle VSync
                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::F3), state: ElementState::Pressed, ..},
                    ..
                } => {
                    self.status.toggle(ViewerStatusBit::VSYNC);
                    self.update_vsync();
                }

                // Non-realtime warnings
                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::F4), state: ElementState::Pressed, ..},
                    ..
                } => {
                    self.status.toggle(ViewerStatusBit::WARN_REALTIME);
                }

                // Full screen
                WindowEvent::KeyboardInput {
                    event: KeyEvent {
                        physical_key: PhysicalKey::Code(KeyCode::F5),
                        state: ElementState::Pressed, ..
                    }, ..
                } => {
                    self.toggle_full_screen();
                }

                // Reset the simulation (the data).
                WindowEvent::KeyboardInput {
                    event: KeyEvent {
                        physical_key: PhysicalKey::Code(KeyCode::Backspace),
                        state: ElementState::Pressed, ..
                    }, ..
                } => {
                    let mut lock = self.shared_state.lock_unpoison();
                    lock.data_passive.reset();
                    lock.data_passive.forward();
                }

                // Cycle to the next camera
                WindowEvent::KeyboardInput {
                    event: KeyEvent {
                        physical_key: PhysicalKey::Code(KeyCode::BracketRight),
                        state: ElementState::Pressed, ..
                    }, ..
                } => {
                    self.cycle_camera(1);
                }

                // Cycle to the previous camera
                WindowEvent::KeyboardInput {
                    event: KeyEvent {
                        physical_key: PhysicalKey::Code(KeyCode::BracketLeft),
                        state: ElementState::Pressed, ..
                    }, ..
                } => {
                    self.cycle_camera(-1);
                }

                // Toggles camera visualization.
                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyC), state: ElementState::Pressed, ..},
                    ..
                } => {
                    if self.modifiers.state().control_key() {  // Control + C is reserved for copy
                        continue;
                    }

                    self.toggle_opt_flag(MjtVisFlag::mjVIS_CAMERA);
                }

                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyU), state: ElementState::Pressed, ..},
                    ..
                } => self.toggle_opt_flag(MjtVisFlag::mjVIS_ACTUATOR),

                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyJ), state: ElementState::Pressed, ..},
                    ..
                } => self.toggle_opt_flag(MjtVisFlag::mjVIS_JOINT),

                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyM), state: ElementState::Pressed, ..},
                    ..
                } => self.toggle_opt_flag(MjtVisFlag::mjVIS_COM),

                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyH), state: ElementState::Pressed, ..},
                    ..
                } => self.toggle_opt_flag(MjtVisFlag::mjVIS_CONVEXHULL),

                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyZ), state: ElementState::Pressed, ..},
                    ..
                } => self.toggle_opt_flag(MjtVisFlag::mjVIS_LIGHT),

                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyT), state: ElementState::Pressed, ..},
                    ..
                } => self.toggle_opt_flag(MjtVisFlag::mjVIS_TRANSPARENT),

                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyI), state: ElementState::Pressed, ..},
                    ..
                } => self.toggle_opt_flag(MjtVisFlag::mjVIS_INERTIA),

                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyE), state: ElementState::Pressed, ..},
                    ..
                } => self.toggle_opt_flag(MjtVisFlag::mjVIS_CONSTRAINT),

                #[cfg(feature = "viewer-ui")]
                WindowEvent::KeyboardInput {
                    event: KeyEvent {physical_key: PhysicalKey::Code(KeyCode::KeyX), state: ElementState::Pressed, ..},
                    ..
                } => self.status.toggle(ViewerStatusBit::UI),

                // Zoom in/out
                WindowEvent::MouseWheel {delta, ..} => {
                    #[cfg(feature = "viewer-ui")]
                    if self.ui.is_covered() {
                        continue;
                    }

                    let value = match delta {
                        MouseScrollDelta::LineDelta(_, down) => down as f64,
                        MouseScrollDelta::PixelDelta(PhysicalPosition {y, ..}) => y * TOUCH_BAR_ZOOM_FACTOR
                    };
                    self.process_scroll(value);
                }

                _ => {}  // ignore other events
            }
        }
    }

    /// Toggles visualization options.
    fn toggle_opt_flag(&mut self, flag: MjtVisFlag) {
        let index = flag as usize;
        self.opt.flags[index] = 1 - self.opt.flags[index];
    }

    /// Cycle MJCF defined cameras.
    fn cycle_camera(&mut self, direction: i32) {
        let ncam = self.ncam;
        if ncam == 0 {  // No cameras, ignore.
            return;
        }

        self.camera.fix((self.camera.fixedcamid + direction).rem_euclid(ncam as i32) as usize);
    }

    /// Toggles full screen mode.
    fn toggle_full_screen(&mut self) {
        let window = &self.adapter.state.as_ref().unwrap().window;
        if window.fullscreen().is_some() {
            window.set_fullscreen(None);
        }
        else {
            window.set_fullscreen(Some(Fullscreen::Borderless(None)));
        }
    }

    /// Processes scrolling events.
    fn process_scroll(&mut self, change: f64) {
        self.camera.move_(
            MjtMouse::mjMOUSE_ZOOM,
            self.shared_state.lock_unpoison().data_passive.model(),
            0.0, -0.05 * change
        );
    }

    /// Processes camera and perturbation movements.
    fn process_cursor_pos(&mut self, x: f64, y: f64) {
        self.raw_cursor_position = (x, y);
        // Calculate the change in mouse position since last call
        let dx = x - self.last_x;
        let dy = y - self.last_y;
        self.last_x = x;
        self.last_y = y;
        let window = &self.adapter.state.as_ref().unwrap().window;
        let modifiers = &self.modifiers.state();
        let buttons = &self.buttons_pressed;
        let shift = modifiers.shift_key();

        // Check mouse presses and move the camera if any of them is pressed
        let action;
        let height = window.inner_size().height as f64;

        let mut lock = self.shared_state.lock_unpoison();
        let ViewerSharedState {data_passive, pert, ..} = lock.deref_mut();
        if buttons.contains(ButtonsPressed::LEFT) {
            if pert.active == MjtPertBit::mjPERT_TRANSLATE as i32 {
                action = if shift {MjtMouse::mjMOUSE_MOVE_H} else {MjtMouse::mjMOUSE_MOVE_V};
            }
            else {
                action = if shift {MjtMouse::mjMOUSE_ROTATE_H} else {MjtMouse::mjMOUSE_ROTATE_V};
            }
        }
        else if buttons.contains(ButtonsPressed::RIGHT) {
            action = if shift {MjtMouse::mjMOUSE_MOVE_H} else {MjtMouse::mjMOUSE_MOVE_V};
        }
        else if buttons.contains(ButtonsPressed::MIDDLE) {
            action = MjtMouse::mjMOUSE_ZOOM;
        }
        else {
            return;  // If buttons aren't pressed, ignore.
        }

        // When the perturbation isn't active, move the camera
        if pert.active == 0 {
            self.camera.move_(
                action,
                data_passive.model(),
                dx / height, dy / height
            );
        }
        else {  // When the perturbation is active, move apply the perturbation.
            pert.move_(data_passive, action, dx / height, dy / height, &self.scene);
        }
    }

    /// Processes left clicks and double left clicks.
    fn process_left_click(&mut self, state: ElementState) {
        let modifier_state = self.modifiers.state();
        let mut lock = self.shared_state.lock_unpoison();
        let ViewerSharedState {data_passive, pert, model_reloaded, ..} = lock.deref_mut();

        // The render thread skips the mutex lock for part of its work, so a model reload defers
        // every operation until the next sync in update_scene.
        if *model_reloaded {
            return;
        }

        match state {
            ElementState::Pressed => {
                // Clicking and holding applies perturbation
                if pert.select > 0 && modifier_state.control_key() {
                    let type_ = if modifier_state.alt_key() {
                        MjtPertBit::mjPERT_TRANSLATE
                    } else {
                        MjtPertBit::mjPERT_ROTATE
                    };
                    pert.start(type_, data_passive, &self.scene);
                }

                // Double click detection
                if self.last_bnt_press_time.elapsed().as_millis() < DOUBLE_CLICK_WINDOW_MS {
                    let cp = self.raw_cursor_position;
                    let x = cp.0;
                    let y = self.rect_full.height as f64 - cp.1;

                    // Obtain the selection 
                    let rect = &self.rect_full;
                    let sel = self.scene.find_selection(
                        data_passive, &self.opt,
                        rect.width as MjtNum / rect.height as MjtNum,
                        (x - rect.left as MjtNum) / rect.width as MjtNum,
                        (y - rect.bottom as MjtNum) / rect.height as MjtNum
                    );

                    // Either track, do nothing, change the look-at point or change the selected target.
                    let (ctrl, alt) = (modifier_state.control_key(), modifier_state.alt_key());
                    if let Some(body_id) = sel.body_id {
                        match (ctrl, alt) {
                            (true, true) => self.camera.track(body_id),  // ctrl + alt
                            (true, false) => {}  // ctrl
                            (false, true) => self.camera.lookat = sel.point,  // alt
                            (false, false) => {  // no ctrl, no alt
                                pert.select = body_id as i32;
                                pert.flexselect = sel.flex_id.map(|v| v as i32).unwrap_or(-1);
                                pert.skinselect = sel.skin_id.map(|v| v as i32).unwrap_or(-1);
                                pert.active = 0;
                                pert.update_local_pos(&sel.point, data_passive);
                            },
                        }
                    }
                    // Reset perturbation.
                    else if !(ctrl || alt) {
                        pert.select = -1;
                        pert.flexselect = -1;
                        pert.skinselect = -1;
                        pert.active = 0;
                    }
                }
                self.last_bnt_press_time = Instant::now();
            },
            ElementState::Released => {
                // Clear perturbation when left click is released.
                pert.active = 0;
            },
        };
    }
}

/// Releases OpenGL resources (rendering context and egui painter) while the
/// GL context is still current.
impl Drop for Viewer {
    fn drop(&mut self) {
        // Ensure the GL context is current before the implicit field drops so that
        // MjrContext::drop (which calls mjr_freeContext) can properly free OpenGL resources.
        if let Some(ref state) = self.adapter.state {
            let _ = state.gl_context.make_current(&state.gl_surface);
        }

        // Release egui painter GL resources while the context is still current.
        #[cfg(feature = "viewer-ui")]
        self.ui.destroy_gl();
    }
}


/// Builder for [`Viewer`].
/// ### Default settings:
/// - `window_name`: MuJoCo Rust Viewer (MuJoCo \<MuJoCo version here\>)
/// - `max_user_geoms`: 0
/// - `vsync`: false
/// - `warn_non_realtime`: false
/// 
#[derive(Debug, Clone)]
pub struct ViewerBuilder {
    /// The name shown on the window decoration.
    window_name: Cow<'static, str>,
    /// Maximum number of geoms that can be given by the user for custom visualization.
    max_user_geoms: usize,
    /// Start the viewer with vertical synchronization. This should be used only if rendering
    /// and simulation are separated by threads and you are ok with [`Viewer::render`]
    /// blocking to achieve the correct refresh rate (of your monitor).
    vsync: bool,

    /// Start the viewer with warnings enabled for non-realtime synchronization.
    /// When this is enabled and the simulation state isn't synced in realtime, an overlay will be displayed
    /// in the bottom right corner indicating the realtime percentage.
    /// The warning will only be shown if the deviation from realtime is larger than 2 %.
    warn_non_realtime: bool,
}

impl ViewerBuilder {
    builder_setters! {
        window_name: S where S: Into<Cow<'static, str>>; "text shown in the title of the window.";
        max_user_geoms: usize; "maximum number of geoms that can be drawn by the user in addition to the regular geoms.";
        vsync: bool; "enable vertical synchronization by default.";
        warn_non_realtime: bool; "enable showing an overlay when the simulation state isn't synced in realtime (deviation larger than 2 %).";
    }
}

impl ViewerBuilder {
    /// Creates a [`ViewerBuilder`] with default settings.
    pub fn new() -> Self {
        Self {
            window_name: Cow::Owned(format!("MuJoCo Rust Viewer (MuJoCo {})", mujoco_version())),
            max_user_geoms: 0, vsync: false, warn_non_realtime: false,
        }
    }

    /// Builds a [`Viewer`] with the configured options.
    /// # Returns
    /// On success, returns [`Ok`] variant containing the [`Viewer`].
    /// # Errors
    /// - [`ViewerError::EventLoopError`] if the event loop fails to initialize.
    /// - [`ViewerError::GlInitFailed`] if OpenGL / window initialization fails.
    /// - [`ViewerError::GlutinError`] if a glutin operation fails.
    /// - [`ViewerError::PainterInitError`] if the UI painter fails to initialize
    ///   (feature `viewer-ui`).
    /// # Panics
    /// Panics if the GL display reports no usable configuration.
    pub fn build_passive(&self, model: &MjModel) -> Result<Viewer, ViewerError> {
        let (w, h) = MJ_VIEWER_DEFAULT_SIZE_PX;
        let mut event_loop = EventLoop::new().map_err(ViewerError::EventLoopError)?;
        let adapter = RenderBase::new(
            w, h,
            self.window_name.to_string(),
            &mut event_loop,
            true  // process events
        )?;

        // Initialize the OpenGL related things
        let RenderBaseGlState {
            gl_context,
            gl_surface,
            window,
            ..
        } = adapter.state.as_ref().unwrap();
        gl_context.make_current(gl_surface).map_err(ViewerError::GlutinError)?;

        // Configure vertical synchronization
        if self.vsync {
            gl_surface.set_swap_interval(
                gl_context,
                glutin::surface::SwapInterval::Wait(NonZero::<u32>::MIN)
            ).map_err(ViewerError::GlutinError)?;
        } else {
            gl_surface.set_swap_interval(gl_context, glutin::surface::SwapInterval::DontWait).map_err(
                ViewerError::GlutinError
            )?;
        }

        event_loop.set_control_flow(winit::event_loop::ControlFlow::Poll);

        let ngeom = model.ffi().ngeom as usize;
        let mut scene = MjvScene::new(model, ngeom + self.max_user_geoms + EXTRA_SCENE_GEOM_SPACE);
        // SAFETY: The OpenGL context was made current above via gl_surface.
        let context = unsafe { Viewer::make_render_context(
            model,
            gl_surface,
            window.scale_factor()
        ) };

        let mut state = ViewerSharedState::new(model, self.max_user_geoms);
        let mut camera = MjvCamera::new_free(model);
        let opt = MjvOption::default();

        // Initialize scene's state (cameras) in the event some event is trigerred sooner than
        // the first scene update.
        scene.update(&mut state.data_passive, &opt, &state.pert, &mut camera);

        let running_flag = state.running.clone();
        let shared_state = Arc::new(Mutex::new(state));

        // OpenGL context proxy
        #[cfg(feature = "viewer-ui")]
        let display = gl_surface.display();
        #[cfg(feature = "viewer-ui")]
        let get_addr = |s: &str| display.get_proc_address(
            &CString::new(s).unwrap()
        );
        // SAFETY: the glow::Context is constructed from a loader function backed by the
        // current glutin Display, which provides valid OpenGL proc addresses.
        #[cfg(feature = "viewer-ui")]
        let gl = unsafe { Arc::new(glow::Context::from_loader_function(get_addr)) };

        // User interface
        #[cfg(feature = "viewer-ui")]
        let ui = ui::ViewerUI::new(model, window, &gl)?;
        let mut status = cfg_select! {
            feature = "viewer-ui" => ViewerStatusBit::UI,
            _ => ViewerStatusBit::HELP,
        };

        status.set(ViewerStatusBit::VSYNC, self.vsync);
        status.set(ViewerStatusBit::WARN_REALTIME, self.warn_non_realtime);

        let size = adapter.state.as_ref().unwrap().window.inner_size();
        debug!("opened the viewer window \"{}\" ({}x{})", self.window_name, size.width, size.height);

        Ok(Viewer {
            scene,
            context,
            camera,
            opt,
            ncam: model.ffi().ncam,
            shared_state,
            running_flag,
            last_x: 0.0,
            last_y: 0.0,
            last_bnt_press_time: Instant::now(),
            fps_timer: Instant::now(),
            fps_smooth: 60.0,
            rect_view: MjrRectangle::default(),
            rect_full: MjrRectangle::default(),
            adapter,
            event_loop,
            modifiers: Modifiers::default(),
            buttons_pressed: ButtonsPressed::empty(),
            raw_cursor_position: (0.0, 0.0),
            #[cfg(feature = "viewer-ui")] ui,
            status,
            screenshot_pending: None,
            #[cfg(feature = "viewer-ui")] gl,
        })
    }
}

/// Delegates to [`ViewerBuilder::new`].
impl Default for ViewerBuilder {
    fn default() -> Self {
        ViewerBuilder::new()
    }
}

bitflags! {
    /// Internal bit-flags that track the on-screen overlays, the side panel and the vsync mode.
    #[derive(Debug)]
    struct ViewerStatusBit: u8 {
        const HELP = 1 << 0;
        const VSYNC = 1 << 1;
        const INFO = 1 << 2;
        const WARN_REALTIME = 1 << 3;
        #[cfg(feature = "viewer-ui")] const UI = 1 << 4;
    }
}

bitflags! {
    /// Boolean flags for tracking button press events.
    #[derive(Debug)]
    struct ButtonsPressed: u8 {
        const LEFT = 1 << 0;
        const MIDDLE = 1 << 1;
        const RIGHT = 1 << 2;
    }
}


/* Deprecated names */
crate::util::renamed_types! {
    MjViewer => Viewer, "use `mujoco_rs::viewer::Viewer` instead";
    MjViewerBuilder => ViewerBuilder, "use `mujoco_rs::viewer::ViewerBuilder` instead";
    MjViewerError => ViewerError, "use `mujoco_rs::viewer::ViewerError` instead";
}

#[cfg(test)]
mod tests {
    use crate::wrappers::mj_editing::{MjSpec, SpecItem, MjtEmbed};

    use super::*;

    /// A model with a free joint, whose `qpos0` holds a unit quaternion.
    const MODEL_FREE: &str =
        "<mujoco><worldbody><body><freejoint/><geom size=\"0.1\"/></body></worldbody></mujoco>";
    /// A model with one hinge joint and a gravity that `MODEL_FREE` does not share.
    const MODEL_HINGE: &str =
        "<mujoco><option gravity=\"0 0 -1\"/><worldbody><body><joint type=\"hinge\"/>\
         <geom size=\"0.1\"/></body></worldbody></mujoco>";

    #[test]
    fn test_update_texture_from_by_reference() {
        let png_path = crate::util::testing::unique_path("viewer_byref_texture.png");
        std::fs::write(&png_path, crate::util::testing::PNG_1X1).unwrap();

        let mut spec = MjSpec::new();
        spec.add_texture()
            .with_file(&png_path)
            .with_name("texture")
            .set_embed(MjtEmbed::mjEMBED_FALSE);

        let model = spec.compile();
        std::fs::remove_file(&png_path).unwrap();
        let model = model.unwrap();
        assert_eq!(model.tex_adr()[0], -1);

        let mut state = ViewerSharedState::new(&model, 0);
        state.update_texture_from(&model, 0).unwrap();
        assert!(state.texture_reupload_pending.contains(&0));
    }

    /// A reload replaces the passive model, so the merge shadow must describe the new one. A stale
    /// shadow makes the next `sync_model` overwrite the caller's own edit.
    #[test]
    fn test_reload_refreshes_the_model_merge_shadow() {
        let mut model_hinge = MjModel::from_xml_string(MODEL_HINGE).unwrap();
        let mut model_free = MjModel::from_xml_string(MODEL_FREE).unwrap();
        let mut state = ViewerSharedState::new(&model_hinge, 0);

        // Fill the shadow with the first model's own gravity, which the second model does not
        // share. Without this the shadow holds MuJoCo's defaults, which already match.
        state.sync_model(&mut model_hinge);

        // A data sync reloads the passive model, and it never merges the options itself.
        {
            let mut data_free = MjData::new(&model_free);
            state.sync_data(&mut data_free);
        }

        // The caller edits its own model after the reload. The viewer changed nothing since, so
        // the edit must reach the passive model instead of being overwritten by it.
        let expected = -5.0;
        model_free.opt_mut().gravity[2] = expected;
        state.sync_model(&mut model_free);
        assert_eq!(
            model_free.ffi().opt.gravity[2], expected,
            "the caller's edit must survive the first sync_model after a reload"
        );
        assert_eq!(
            state.data_passive.model().ffi().opt.gravity[2], expected,
            "the edit must also reach the passive model"
        );
    }
}
