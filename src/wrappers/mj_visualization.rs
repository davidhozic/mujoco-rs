//! Definitions related to visualization.
use std::default::Default;
use std::mem::MaybeUninit;
use std::sync::Arc;
use std::ptr;

use log::warn;

use super::mj_rendering::{MjrContext, MjrRectangle};
use super::mj_primitive::{MjtNum, MjtByte, MjtSize};
use super::mj_model::{MjModel, MjModelLayout, MjtGeom, MjtObj};
use super::mj_model::traits::ModelType;
use super::mj_data::MjData;
use crate::{array_slice_dyn, c_str_as_str_method};
use crate::util::default_from_c;
use crate::util::checked_c_len;
use crate::error::MjSceneError;
use crate::getter_setter;
use crate::mujoco_c::*;

/// Result of a mouse-based selection query via [`MjvScene::find_selection`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SceneSelection {
    /// Selected body id, or `None` if nothing was selected.
    pub body_id: Option<usize>,
    /// Selected geom id, or `None` if nothing was selected.
    pub geom_id: Option<usize>,
    /// Selected flex id, or `None` if nothing was selected.
    pub flex_id: Option<usize>,
    /// Selected skin id, or `None` if nothing was selected.
    pub skin_id: Option<usize>,
    /// 3D world coordinates of the selection point; `[0.0; 3]` when nothing was selected.
    pub point: [MjtNum; 3],
}

/* Types */
/// These are the available categories of geoms in the abstract visualizer. The bitmask selects the
/// categories that [`MjvScene::update_with_catmask`] adds to the scene.
pub type MjtCatBit = mjtCatBit;

/// These are the mouse actions that the abstract visualizer recognizes. It is up to the user to intercept mouse events
/// and translate them into these actions, as illustrated in MuJoCo's `simulate` application.
pub type MjtMouse = mjtMouse;

/// These bitmasks enable the translational and rotational components of the mouse perturbation. For the regular mouse,
/// only one can be enabled at a time. For the 3D mouse (SpaceNavigator) both can be enabled simultaneously. They are used
/// in `mjvPerturb.active`.
pub type MjtPertBit = mjtPertBit;

/// These are the possible camera types, used in `mjvCamera.type`.
pub type MjtCamera = mjtCamera;

// Compile-time verification that TryFrom discriminant values match the actual enum variants.
const _: () = {
    assert!(MjtCamera::mjCAMERA_FREE as i32 == 0);
    assert!(MjtCamera::mjCAMERA_TRACKING as i32 == 1);
    assert!(MjtCamera::mjCAMERA_FIXED as i32 == 2);
    assert!(MjtCamera::mjCAMERA_USER as i32 == 3);
};

impl TryFrom<i32> for MjtCamera {
    type Error = MjSceneError;
    fn try_from(value: i32) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::mjCAMERA_FREE),
            1 => Ok(Self::mjCAMERA_TRACKING),
            2 => Ok(Self::mjCAMERA_FIXED),
            3 => Ok(Self::mjCAMERA_USER),
            _ => Err(MjSceneError::InvalidCameraType(value))
        }
    }
}

/// These are the abstract visualization elements that can have text labels. Used in `mjvOption.label`.
pub type MjtLabel = mjtLabel;

/// These are the MuJoCo objects whose spatial frames can be rendered. Used in `mjvOption.frame`.
pub type MjtFrame = mjtFrame;

/// These are indices in the array `mjvOption.flags`, whose elements enable/disable the visualization of the
/// corresponding model or decoration element.
pub type MjtVisFlag = mjtVisFlag;

/// These are indices in the array `mjvScene.flags`, whose elements enable/disable OpenGL rendering effects.
pub type MjtRndFlag = mjtRndFlag;

/// These are the possible stereo rendering types. They are used in `mjvScene.stereo`.
pub type MjtStereo = mjtStereo;
/**********************************************************************************************************************/

/***********************************************************************************************************************
** MjvPerturb
***********************************************************************************************************************/
/// Mouse perturbation state (selected body/flex/skin, interaction mode, reference position/orientation, local position).
pub type MjvPerturb = mjvPerturb;
default_from_c!(MjvPerturb, mjv_defaultPerturb);

impl MjvPerturb {
    /// Initializes the perturbation state for mouse interaction of the given `type_`.
    /// Must be called before [`MjvPerturb::move_`].
    ///
    /// # Panics
    /// - Panics if `self.flexselect` is greater than or equal to the number of flexes in the model
    ///   of `data`.
    /// - Panics if `self.select` is a body (`0 < select < nbody`) but `scene` has no valid
    ///   cameras (see [`MjvScene::update`]).
    pub fn start<M: ModelType>(&mut self, type_: MjtPertBit, data: &mut MjData<M>, scene: &MjvScene) {
        // mjv_initPerturb indexes flex_rigid, flex_edgenum and flex_vertnum by flexselect after
        // testing only that it is not negative.
        let nflex = data.model().nflex();
        assert!(
            (self.flexselect as MjtSize) < nflex,
            "selected flex id {} is out of range for a model with {nflex} flexes", self.flexselect
        );
        if self.selects_body(data.model()) {
            scene.assert_valid_cameras();
        }
        let model_ffi = data.model().ffi();
        unsafe { mjv_initPerturb(model_ffi, data.ffi_mut(), scene.ffi(), self); }
        self.active = type_ as i32;
    }

    /// Move an object with mouse. Wraps [`mjv_movePerturb`].
    ///
    /// # Panics
    /// If `self.select` is a body (`0 < select < nbody`) but `action` is not
    /// [`MjtMouse::mjMOUSE_ZOOM`]:
    /// - Panics if `action` is [`MjtMouse::mjMOUSE_NONE`], [`MjtMouse::mjMOUSE_TURN_V`] or
    ///   [`MjtMouse::mjMOUSE_TURN_H`].
    /// - Panics if `scene` has no valid cameras (see [`MjvScene::update`]).
    pub fn move_<M: ModelType>(&mut self, data: &MjData<M>, action: MjtMouse, dx: MjtNum, dy: MjtNum, scene: &MjvScene) {
        if self.selects_body(data.model()) && action != MjtMouse::mjMOUSE_ZOOM {
            assert!(
                !matches!(action, MjtMouse::mjMOUSE_NONE | MjtMouse::mjMOUSE_TURN_V | MjtMouse::mjMOUSE_TURN_H),
                "mouse action {action:?} cannot move a perturbation"
            );
            scene.assert_valid_cameras();
        }
        unsafe { mjv_movePerturb(data.model().ffi(), data.ffi(), action as i32, dx, dy, scene.ffi(), self); }
    }

    /// Reports whether `self.select` points to a body of `model` that is not the world-body.
    fn selects_body(&self, model: &MjModel) -> bool {
        self.select > 0 && i64::from(self.select) < model.nbody()
    }

    /// Apply perturbation pose and force.
    ///
    /// # Note
    /// This method **zeroes `xfrc_applied`** for all bodies before applying the perturbation
    /// force. Any external forces set on `data` before calling this method will be cleared.
    /// If you need to preserve external forces, apply them *after* calling this method.
    pub fn apply<M: ModelType>(&mut self, data: &mut MjData<M>) {
        data.xfrc_applied_mut().fill([0.0; 6]);
        let model_ffi = data.model().ffi();
        unsafe { mjv_applyPerturbPose(model_ffi, data.ffi_mut(), self, 0); }
        let model_ffi = data.model().ffi();
        unsafe { mjv_applyPerturbForce(model_ffi, data.ffi_mut(), self); }
    }

    /// Updates the body-local position of the selection point.
    ///
    /// # Panics
    /// Panics if `self.select` is out of range for the `xpos`/`xmat` arrays (i.e., negative or
    /// `>= nbody`). In debug builds, a dedicated assertion fires first for the negative case.
    pub fn update_local_pos<M: ModelType>(&mut self, selection_xyz: &[MjtNum; 3], data: &MjData<M>) {
        debug_assert!(self.select >= 0, "invalid selecting when calling update_local_pos");
        let select = self.select as usize;
        let body_xpos = &data.xpos()[select];
        let body_xmat = &data.xmat()[select];
        // Inverse transform into the local frame of the body.
        // mju_sub3 equivalent
        let tmp = [
            selection_xyz[0] - body_xpos[0],
            selection_xyz[1] - body_xpos[1],
            selection_xyz[2] - body_xpos[2],
        ];
        // mju_mulMatTVec3 equivalent (mat is row-major 3x3)
        self.localpos = [
            body_xmat[0] * tmp[0] + body_xmat[3] * tmp[1] + body_xmat[6] * tmp[2],
            body_xmat[1] * tmp[0] + body_xmat[4] * tmp[1] + body_xmat[7] * tmp[2],
            body_xmat[2] * tmp[0] + body_xmat[5] * tmp[1] + body_xmat[8] * tmp[2],
        ];
    }
}



/***********************************************************************************************************************
** MjvCamera
***********************************************************************************************************************/
/// Abstract camera parameters (type, fixed/tracking ids, lookat, distance, azimuth and elevation
/// in degrees, orthographic mode).
pub type MjvCamera = mjvCamera;
impl MjvCamera {
    /// Creates a new free camera.
    /// By default, the camera will look at the center of the model.
    pub fn new_free(model: &MjModel) -> Self {
        let mut camera: mjvCamera_ = Self::default();
        unsafe { mjv_defaultFreeCamera(model.ffi(), &mut camera); }
        camera
    }

    /// Creates a new fixed camera.
    ///
    /// # Panics
    /// Panics if `camera_id` is larger than [`i32::MAX`].
    pub fn new_fixed(camera_id: usize) -> Self {
        mjvCamera_ {
            type_: MjtCamera::mjCAMERA_FIXED as i32,
            fixedcamid: checked_c_len(camera_id),
            ..Self::default()
        }
    }

    /// Creates a new tracking camera to track a body with the given `tracking_id`.
    ///
    /// # Panics
    /// Panics if `tracking_id` is larger than [`i32::MAX`].
    pub fn new_tracking(tracking_id: usize) -> Self {
        mjvCamera_ {
            type_: MjtCamera::mjCAMERA_TRACKING as i32,
            trackbodyid: checked_c_len(tracking_id),
            ..Self::default()
        }
    }

    /// Creates a new camera of user type.
    pub fn new_user() -> Self {
        mjvCamera_ {
            type_: MjtCamera::mjCAMERA_USER as i32,
            ..Self::default()
        }
    }

    /// Sets the camera into tracking mode.
    ///
    /// # Panics
    /// Panics if `tracking_id` is larger than [`i32::MAX`].
    pub fn track(&mut self, tracking_id: usize) {
        let tracking_id = checked_c_len(tracking_id);
        self.type_ = MjtCamera::mjCAMERA_TRACKING as i32;
        self.fixedcamid = -1;
        self.trackbodyid = tracking_id;
    }

    /// Sets the camera free from tracking.
    pub fn free(&mut self) {
        self.trackbodyid = -1;
        self.type_ = MjtCamera::mjCAMERA_FREE as i32;
    }

    /// Sets the camera to a fixed `camera_id`.
    ///
    /// # Panics
    /// Panics if `camera_id` is larger than [`i32::MAX`].
    pub fn fix(&mut self, camera_id: usize) {
        let camera_id = checked_c_len(camera_id);
        self.type_ = MjtCamera::mjCAMERA_FIXED as i32;
        self.fixedcamid = camera_id;
        self.trackbodyid = -1;
    }

    /// Move camera with mouse.
    ///
    /// # Panics
    /// - Panics if `action` is [`MjtMouse::mjMOUSE_NONE`].
    /// - Panics if `action` is a move or turn action and `self.type_` is not
    ///   [`MjtCamera::mjCAMERA_FREE`], [`MjtCamera::mjCAMERA_TRACKING`] or
    ///   [`MjtCamera::mjCAMERA_FIXED`].
    pub fn move_(&mut self, action: MjtMouse, model: &MjModel, dx: MjtNum, dy: MjtNum) {
        assert!(
            action != MjtMouse::mjMOUSE_NONE,
            "mouse actions must not be {action:?} for camera movements."
        );

        // Move and turn call mjv_cameraFrame, which ends the process through mjERROR for other
        // camera types.
        let framed = [
            MjtCamera::mjCAMERA_FREE, MjtCamera::mjCAMERA_TRACKING, MjtCamera::mjCAMERA_FIXED,
        ].iter().any(|&camera_type| self.type_ == camera_type as i32);
        assert!(
            framed || !matches!(action, MjtMouse::mjMOUSE_MOVE_V | MjtMouse::mjMOUSE_MOVE_H
                | MjtMouse::mjMOUSE_TURN_V | MjtMouse::mjMOUSE_TURN_H
                | MjtMouse::mjMOUSE_MOVE_V_REL | MjtMouse::mjMOUSE_MOVE_H_REL),
            "camera type must be free, tracking or fixed for a move or turn action"
        );
        unsafe { mjv_moveCamera(model.ffi(), action as i32, dx, dy, self); };
    }

    /// Panics when the camera is not free, tracking or fixed, with proper IDs in latter case.
    fn assert_valid(&self, model: &MjModel) {
        if self.type_ == MjtCamera::mjCAMERA_FIXED as i32 {
            let ncam = model.ncam();
            assert!(
                self.fixedcamid >= 0 && i64::from(self.fixedcamid) < ncam,
                "fixed camera id {} is out of range for a model with {ncam} cameras", self.fixedcamid
            );
        } else {
            assert!(
                [MjtCamera::mjCAMERA_FREE, MjtCamera::mjCAMERA_TRACKING].iter().any(|&t| self.type_ == t as i32),
                "camera type {} is not free, tracking or fixed", self.type_
            );
        }
    }

    /// Get the camera coordinate frame (pos, forward, up, right).
    ///
    /// # Panics
    /// - Panics if `self.type_` is not [`MjtCamera::mjCAMERA_FREE`],
    ///   [`MjtCamera::mjCAMERA_TRACKING`] or [`MjtCamera::mjCAMERA_FIXED`].
    ///- Panics if camera IDs are out of range, per-selected camera type.
    pub fn frame<M: ModelType>(&self, data: &MjData<M>) -> ([MjtNum; 3], [MjtNum; 3], [MjtNum; 3], [MjtNum; 3]) {
        // mjv_cameraFrame indexes cam_xmat/cam_xpos by fixedcamid and subtree_com by trackbodyid
        // without an upper bound; no other branch indexes a model or data array.
        self.assert_valid(data.model());
        if self.type_ == MjtCamera::mjCAMERA_TRACKING as i32 {
            let nbody = data.model().nbody();
            assert!(
                (self.trackbodyid as i64) < nbody,
                "tracked body id {} is out of range for a model with {} bodies",
                self.trackbodyid, nbody
            );
        }

        let mut headpos = [0.0; 3];
        let mut forward = [0.0; 3];
        let mut up = [0.0; 3];
        let mut right = [0.0; 3];
        unsafe {
            mjv_cameraFrame(
                &mut headpos, &mut forward, &mut up, &mut right,
                data.ffi(), self
            );
        }
        (headpos, forward, up, right)
    }

    /// Compute the `frustum` (zver, zhor, zclip) suitable for rendering.
    ///
    /// # Panics
    /// - Panics if `self.type_` is not [`MjtCamera::mjCAMERA_FREE`],
    ///   [`MjtCamera::mjCAMERA_TRACKING`] or [`MjtCamera::mjCAMERA_FIXED`].
    /// - Panics if this is a fixed camera whose `fixedcamid` is out of range for `model`.
    pub fn frustum(&self, model: &MjModel) -> ([f32; 2], [f32; 2], [f32; 2]) {
        self.assert_valid(model);
        let mut zver = [0.0; 2];
        let mut zhor = [0.0; 2];
        let mut zclip = [0.0; 2];
        unsafe {
            mjv_cameraFrustum(
                &mut zver, &mut zhor, &mut zclip,
                model.ffi(), self
            );
        }
        (zver, zhor, zclip)
    }
}

default_from_c!(MjvCamera, mjv_defaultCamera);

/***********************************************************************************************************************
** mjvGLCamera
***********************************************************************************************************************/
/// OpenGL camera parameters (position, forward/up vectors, frustum planes).
pub type MjvGLCamera = mjvGLCamera;

/// OpenGL camera parameters (position, forward/up vectors, frustum planes). Alias of
/// [`MjvGLCamera`].
pub type MjrCamera = mjrCamera;

impl MjvGLCamera {
    /// Average the current MjvGLCamera with the `other` MjvGLCamera.
    ///
    /// # Panics
    /// Panics if `self.orthographic` and `other.orthographic` differ.
    pub fn average_camera(&self, other: &Self) -> Self {
        assert!(
            self.orthographic == other.orthographic,
            "cannot average a perspective camera and an orthographic camera"
        );
        unsafe { mjv_averageCamera (self, other) }
    }
}

/***********************************************************************************************************************
** MjvGeom
***********************************************************************************************************************/
/// Visual geometry element (type, size, material, RGBA, label, etc.) used in a scene.
///
/// The `size` field is the scale in X, Y and Z:
/// - sphere: `[radius, radius, radius]`;
/// - capsule, cylinder: `[radius, radius, half_length]`;
/// - box, ellipsoid: half-sizes.
///
/// This is different from [`MjvScene::create_geom`], which takes the same sizes as the
/// MJCF (XML) and converts them. E.g., a capsule is `[radius, half_length, 0.0]`.
pub type MjvGeom = mjvGeom;

impl MjvGeom {
    /// Sets the geom so that it acts as a connector (line, arrow, etc.) between
    /// two 3D points. `width` is the connector radius in length units, or its width in pixels for
    /// `mjGEOM_LINE`.
    ///
    /// Wraps [`mjv_connector`]. The connector type
    /// is taken from the geom's current [`type_`](MjvGeom::type_) field, so
    /// set it to the desired connector type (e.g. `mjGEOM_LINE`, `mjGEOM_ARROW`)
    /// **before** calling this method, or initialize the geom
    /// with that type via [`MjvScene::create_geom`].
    ///
    /// # Panics
    /// Panics if the type is not `mjGEOM_CAPSULE`, `mjGEOM_CYLINDER`, `mjGEOM_ARROW`,
    /// `mjGEOM_ARROW1`, `mjGEOM_ARROW2` or `mjGEOM_LINE`.
    pub fn connect(&mut self, width: MjtNum, from: [MjtNum; 3], to: [MjtNum; 3]) {
        assert!(
            [
                MjtGeom::mjGEOM_CAPSULE, MjtGeom::mjGEOM_CYLINDER, MjtGeom::mjGEOM_ARROW,
                MjtGeom::mjGEOM_ARROW1, MjtGeom::mjGEOM_ARROW2, MjtGeom::mjGEOM_LINE,
            ].iter().any(|&connector| self.type_ == connector as i32),
            "geom type {} is not a connector type", self.type_
        );
        unsafe {
            mjv_connector(self, self.type_, width, &from, &to);
        }
    }

    /// Compatibility method to convert the `label` attribute into a `String`.
    pub fn label(&self) -> String {
        let len = self.label.iter().position(|&c| c == 0).unwrap_or(self.label.len());
        // SAFETY: i8 and u8 have identical size (1) and alignment (1).
        let bytes: &[u8] = bytemuck::cast_slice(&self.label[..len]);
        String::from_utf8_lossy(bytes).to_string()
    }

    /// Writes `s` into the fixed-size label buffer, NUL-terminating it.
    /// # Errors
    /// Returns [`MjSceneError::NonAsciiLabel`] when `s` contains non-ASCII characters.
    /// Returns [`MjSceneError::LabelTooLong`] when `s` exceeds the buffer capacity
    /// (`self.label.len() - 1` bytes).
    pub fn set_label(&mut self, s: &str) -> Result<(), MjSceneError> {
        if !s.is_ascii() {
            return Err(MjSceneError::NonAsciiLabel);
        }
        let capacity = self.label.len() - 1;
        if s.len() > capacity {
            return Err(MjSceneError::LabelTooLong { len: s.len(), capacity });
        }
        let target: &mut [u8] = bytemuck::cast_slice_mut(&mut self.label[..s.len()]);
        target.copy_from_slice(s.as_bytes());
        self.label[s.len()] = 0;
        Ok(())
    }
}

impl Default for MjvGeom {
    /// Creates a default [`MjvGeom`], which is a gray decorative sphere with a
    /// radius of 0.1 at the origin.
    ///
    /// All ids (`objid`, `matid`, `texid`, `dataid`, `segid`) are `-1` (none).
    fn default() -> Self {
        // SAFETY: Zero-bytes are valid for mjvGeom. Nulls are valid optional parameters.
        let mut geom = unsafe {
            let mut geom = MaybeUninit::<Self>::zeroed().assume_init();
            mjv_initGeom(
                &mut geom, MjtGeom::mjGEOM_SPHERE as i32,
                ptr::null(), ptr::null(), ptr::null(), ptr::null()
            );
            geom
        };

        // Not set by mjv_initGeom.
        geom.objtype  = MjtObj::mjOBJ_UNKNOWN as i32;
        geom.objid    = -1;
        geom.category = MjtCatBit::mjCAT_DECOR as i32;
        geom.segid    = -1;
        geom
    }
}

/***********************************************************************************************************************
** MjvLight
***********************************************************************************************************************/
/// Visual light source parameters (position, direction, ambient/diffuse/specular RGB, etc.).
pub type MjvLight = mjvLight;

/***********************************************************************************************************************
** MjvOption
***********************************************************************************************************************/
/// Visualization rendering options (flags, label types, frame display, etc.).
pub type MjvOption = mjvOption;
default_from_c!(MjvOption, mjv_defaultOption);

/***********************************************************************************************************************
** MjvFigure
***********************************************************************************************************************/
/// Abstraction for plotting figures.
pub type MjvFigure = mjvFigure;
impl Default for MjvFigure {
    fn default() -> Self {
        *Self::new_boxed()
    }
}

impl MjvFigure {
    /// Instantiates a new figure with default values, allocated on the heap.
    ///
    /// `MjvFigure` is ~800 KB; this constructor avoids placing it on the stack.
    pub fn new_boxed() -> Box<Self> {
        let mut opt = Box::new(MaybeUninit::uninit());
        // SAFETY: mjv_defaultFigure initializes all fields to valid defaults;
        // the MaybeUninit pointer is valid and aligned.
        unsafe {
            mjv_defaultFigure(opt.as_mut_ptr());
            opt.assume_init()
        }
    }

    /// Draws the 2D figure to the `viewport` on screen.
    ///
    /// Wraps [`mjr_figure`].
    ///
    /// # Safety
    /// Every `linepnt` entry must lie within `0..=mjMAXLINEPNT`, the capacity of the matching
    /// `linedata` row. Automated checks from Rust side are too expensive.
    ///
    /// `xformat`, `yformat`, `minwidth`, `title`, `xlabel` and each used `linename` row must be
    /// NUL-terminated and can only contain bytes below `0x7F`, because the renderer uses them as
    /// indices into a table of 127 character widths. `xformat` and `yformat` must each be a `printf`
    /// format that consumes exactly one `double` argument (e.g., `%.1f`).
    ///
    /// `legendoffset` must not be negative if `flg_legend` is set.
    ///
    /// If `flg_selection` is set, the highlighted line must have at least one point. A line is highlighted
    /// through `highlightid` and also when the `highlight` position is over its legend entry.
    pub unsafe fn draw(&mut self, viewport: MjrRectangle, context: &MjrContext) {
        // SAFETY: the caller upholds the `# Safety` contract.
        unsafe { mjr_figure(viewport, self, context.ffi()) };
    }
}

/// Figure options.
impl MjvFigure {
    getter_setter! {with, get, set, [
        flg_legend: bool; "whether to show legend.";
        flg_extend: bool; "whether to automatically extend axis ranges to fit data.";
        flg_barplot: bool; "whether to isolate line segments.";
        flg_selection: bool; "whether to show vertical selection line.";
        flg_symmetric: bool; "whether to make y-axis symmetric.";
    ]}

    // style settings
    getter_setter! {with, [
        gridsize: [i32; 2]; "number of grid points in (x, y).";
        gridrgb: [f32; 3]; "grid line RGB color.";
        figurergba: [f32; 4]; "figure RGBA color.";
        panergba: [f32; 4]; "pane RGBA color.";
        legendrgba: [f32; 4]; "legend RGBA color.";
        textrgb: [f32; 3]; "text RGB color.";
        linergb: [[f32; 3]; mjMAXLINE as usize]; "line colors.";
        range: [[f32; 2]; 2]; "axis ranges (min >= max means automatic).";
    ]}

    c_str_as_str_method! {with, get, set {
        xlabel; "the x-axis label.";
        title; "the title.";
        xformat; "the x-axis C's printf format (e.g., `%.1f`).";
        yformat; "the y-axis C's printf format (e.g., `%.1f`).";
        linename [plot_index: usize]; "the line name of plot with `plot_index`.";
    }}
}

/// Plot data manipulation
impl MjvFigure {

    /// Checks if the buffer is full for plot with `plot_index`.
    ///
    /// # Panics
    /// Panics if `plot_index >= mjMAXLINE`.
    ///
    /// Use [`MjvFigure::try_full`] for a fallible alternative.
    pub fn full(&self, plot_index: usize) -> bool {
        self.try_full(plot_index).unwrap()
    }

    /// Checks if the buffer is full for plot with `plot_index`.
    ///
    /// # Errors
    /// Returns [`MjSceneError::InvalidPlotIndex`] if `plot_index >= mjMAXLINE`.
    ///
    /// Use [`MjvFigure::full`] for a panicking alternative.
    pub fn try_full(&self, plot_index: usize) -> Result<bool, MjSceneError> {
        Ok(self.point_count(plot_index)? >= self.linedata[plot_index].len() / 2)
    }

    /// Checks if the buffer is empty for plot with `plot_index`.
    ///
    /// # Panics
    /// Panics if `plot_index >= mjMAXLINE`.
    ///
    /// Use [`MjvFigure::try_empty`] for a fallible alternative.
    pub fn empty(&self, plot_index: usize) -> bool {
        self.try_empty(plot_index).unwrap()
    }

    /// Checks if the buffer is empty for plot with `plot_index`.
    ///
    /// # Errors
    /// Returns [`MjSceneError::InvalidPlotIndex`] if `plot_index >= mjMAXLINE`.
    ///
    /// Use [`MjvFigure::empty`] for a panicking alternative.
    pub fn try_empty(&self, plot_index: usize) -> Result<bool, MjSceneError> {
        Ok(self.point_count(plot_index)? == 0)
    }

    /// Pushes a new data point to buffer for the specific plot with `plot_index`.
    ///
    /// # Errors
    /// Returns [`MjSceneError::InvalidPlotIndex`] if `plot_index >= mjMAXLINE`.
    /// Returns [`MjSceneError::FigureBufferFull`] if the buffer for
    /// `plot_index` is already at capacity.
    pub fn push(&mut self, plot_index: usize, x: f32, y: f32) -> Result<(), MjSceneError> {
        let point_index = self.point_count(plot_index)?;
        let plot = &mut self.linedata[plot_index];
        let capacity = plot.len() / 2;
        if point_index >= capacity {
            return Err(MjSceneError::FigureBufferFull { plot_index, capacity });
        }
        plot[2 * point_index] = x;
        plot[2 * point_index + 1] = y;
        self.linepnt[plot_index] = point_index as i32 + 1;
        Ok(())
    }

    /// Overrides existing data with a new data point at a specific `point_index` for specific plot with `plot_index`.
    ///
    /// # Panics
    /// Panics if `point_index` is at or above the plot capacity of
    /// `linedata[plot_index].len() / 2` points, which `linepnt[plot_index]` allows when it is
    /// itself above the capacity.
    ///
    /// # Errors
    /// Returns [`MjSceneError::InvalidPlotIndex`] if `plot_index >= mjMAXLINE`.
    /// Returns [`MjSceneError::FigureIndexOutOfBounds`] if `point_index` is
    /// not within the current data range for the given plot.
    pub fn set_at(
        &mut self,
        plot_index: usize,
        point_index: usize,
        x: f32,
        y: f32,
    ) -> Result<(), MjSceneError> {
        let current_len = self.point_count(plot_index)?;
        if point_index >= current_len {
            return Err(MjSceneError::FigureIndexOutOfBounds {
                plot_index,
                point_index,
                current_len,
            });
        }
        let plot = &mut self.linedata[plot_index];
        plot[2 * point_index] = x;
        plot[2 * point_index + 1] = y;
        Ok(())
    }

    /// Clears the plot with `maybe_plot_index`.
    /// If `maybe_plot_index` is [`None`], all plots will be cleared.
    ///
    /// # Panics
    /// Panics if `maybe_plot_index` is `Some(i)` and `i >= mjMAXLINE`.
    pub fn clear(&mut self, maybe_plot_index: Option<usize>) {
        if let Some(plot_index) = maybe_plot_index {
            self.linepnt[plot_index] = 0;
        } else {
            self.linepnt.fill(0);
        }
    }

    /// Pops the first element from the plot data of plot with `plot_index`.
    ///
    /// # Returns
    /// Returns `Some((x, y))` when the plot contains any elements, otherwise `None` is returned.
    ///
    /// # Panics
    /// Panics if `plot_index >= mjMAXLINE`, or if `linepnt[plot_index]` is above the
    /// plot capacity of `linedata[plot_index].len() / 2` points.
    ///
    /// Use [`MjvFigure::try_pop_front`] for a fallible alternative.
    pub fn pop_front(&mut self, plot_index: usize) -> Option<(f32, f32)> {
        self.try_pop_front(plot_index).unwrap()
    }

    /// Pops the first element from the plot data of plot with `plot_index`.
    ///
    /// # Panics
    /// Panics if `linepnt[plot_index]` is above the plot capacity of
    /// `linedata[plot_index].len() / 2` points.
    ///
    /// # Errors
    /// Returns [`MjSceneError::InvalidPlotIndex`] if `plot_index >= mjMAXLINE`.
    ///
    /// Returns `Ok(Some((x, y)))` when the plot contains elements, `Ok(None)` when empty.
    ///
    /// Use [`MjvFigure::pop_front`] for a panicking alternative.
    pub fn try_pop_front(&mut self, plot_index: usize) -> Result<Option<(f32, f32)>, MjSceneError> {
        let len = self.point_count(plot_index)?;
        if len == 0 {
            return Ok(None);
        }
        let plot_data = &mut self.linedata[plot_index];
        let first = (plot_data[0], plot_data[1]);
        plot_data.copy_within(2..len * 2, 0);
        self.linepnt[plot_index] -= 1;
        Ok(Some(first))
    }

    /// Pops the last element from the plot data of plot with `plot_index`.
    ///
    /// # Returns
    /// Returns `Some((x, y))` when the plot contains any elements, otherwise `None` is returned.
    ///
    /// # Panics
    /// Panics if `plot_index >= mjMAXLINE`, or if `linepnt[plot_index]` is above the
    /// plot capacity of `linedata[plot_index].len() / 2` points.
    ///
    /// Use [`MjvFigure::try_pop_back`] for a fallible alternative.
    pub fn pop_back(&mut self, plot_index: usize) -> Option<(f32, f32)> {
        self.try_pop_back(plot_index).unwrap()
    }

    /// Pops the last element from the plot data of plot with `plot_index`.
    ///
    /// # Panics
    /// Panics if `linepnt[plot_index]` is above the plot capacity of
    /// `linedata[plot_index].len() / 2` points.
    ///
    /// # Errors
    /// Returns [`MjSceneError::InvalidPlotIndex`] if `plot_index >= mjMAXLINE`.
    ///
    /// Returns `Ok(Some((x, y)))` when the plot contains elements, `Ok(None)` when empty.
    ///
    /// Use [`MjvFigure::pop_back`] for a panicking alternative.
    pub fn try_pop_back(&mut self, plot_index: usize) -> Result<Option<(f32, f32)>, MjSceneError> {
        let old_len = self.point_count(plot_index)?;
        if old_len == 0 {
            return Ok(None);
        }
        let plot_data = &mut self.linedata[plot_index];
        let new_start = (old_len - 1) * 2;
        self.linepnt[plot_index] -= 1;
        Ok(Some((plot_data[new_start], plot_data[new_start + 1])))
    }

    /// Cuts the first `n` elements from the plot data of plot with `plot_index`.
    ///
    /// If `n` exceeds the current length, this is a no-op.
    ///
    /// # Panics
    /// Panics if `linepnt[plot_index]` is above the plot capacity of
    /// `linedata[plot_index].len() / 2` points.
    ///
    /// # Errors
    /// Returns [`MjSceneError::InvalidPlotIndex`] if `plot_index >= mjMAXLINE`.
    pub fn cut_front(&mut self, plot_index: usize, n: usize) -> Result<(), MjSceneError> {
        let len = self.point_count(plot_index)?;
        if len < n {
            return Ok(());
        }

        self.linedata[plot_index].copy_within(2 * n..len * 2, 0);
        self.linepnt[plot_index] -= n as i32;
        Ok(())
    }

    /// Cuts the last `n` elements from the plot data of plot with `plot_index`.
    ///
    /// If `n` exceeds the current length, this is a no-op.
    ///
    /// # Errors
    /// Returns [`MjSceneError::InvalidPlotIndex`] if `plot_index >= mjMAXLINE`.
    pub fn cut_end(&mut self, plot_index: usize, n: usize) -> Result<(), MjSceneError> {
        let len = self.point_count(plot_index)?;
        if len < n {
            return Ok(());
        }
        self.linepnt[plot_index] -= n as i32;
        Ok(())
    }

    /// Returns `linepnt[plot_index]` as a point count. A negative entry counts as 0.
    fn point_count(&self, plot_index: usize) -> Result<usize, MjSceneError> {
        self.linepnt.get(plot_index)
            .map(|&count| count.max(0) as usize)
            .ok_or(MjSceneError::InvalidPlotIndex { plot_index, max_plots: self.linepnt.len() })
    }
}


/***********************************************************************************************************************
** MjvScene
***********************************************************************************************************************/
/// 3D scene visualization.
/// This struct provides a way to render visual-only geometry.
///
/// The scene does not hold a reference to the model.
/// Trying to use an existing scene with an incompatible model (see
/// [`MjvScene::is_compatible_with_model`]) will result in a panic.
#[derive(Debug)]
pub struct MjvScene {
    ffi: Box<mjvScene>,
    layout: Arc<MjModelLayout>,
    nflexedge: MjtSize,
    nflexvert: MjtSize,
    nskinvert: MjtSize,
    nmat: MjtSize,
    ntex: MjtSize,
}

impl MjvScene {
    /// Creates a new scene for `model`, allocating space for up to `max_geom` geoms.
    ///
    /// # Panics
    /// Panics if `max_geom` exceeds [`i32::MAX`].
    pub fn new(model: &MjModel, max_geom: usize) -> Self {
        let model_ffi = model.ffi();
        let layout = Arc::clone(model.layout());

        // SAFETY: The struct memory gets initialized properly before assumed initialized.
        // The uninitialized memory, not part of the struct, gets zeroed below this unsafe block.
        let scene = unsafe {
            let mut t = Box::new_uninit();
            mjv_defaultScene(t.as_mut_ptr());
            mjv_makeScene(model_ffi, t.as_mut_ptr(), checked_c_len(max_geom));
            t.assume_init()
        };

        // Zero uninitialized memory that `mjv_makeScene` allocated.
        let nflex = scene.nflex as usize;
        let nface = if scene.flexfacenum.is_null() {
            0
        } else {
            // SAFETY: scene.flexfacenum is non-null and scene.nflex is guaranteed
            // correct by MuJoCo code.
            unsafe { std::slice::from_raw_parts(scene.flexfacenum, nflex) }
            .iter().map(|&n| n as usize).sum()
        };
        let nflexvert = model_ffi.nflexvert as usize;
        let nskinvert = model_ffi.nskinvert as usize;
        let maxgeom = scene.maxgeom as usize;
        let buffers: [(*mut u8, usize); 9] = [
            (scene.geoms.cast(),        maxgeom * size_of::<mjvGeom>()),
            (scene.geomorder.cast(),    maxgeom * size_of::<i32>()),
            (scene.flexfaceused.cast(), nflex * size_of::<i32>()),
            (scene.flexvert.cast(),     3 * nflexvert * size_of::<f32>()),
            (scene.flexface.cast(),     9 * nface * size_of::<f32>()),
            (scene.flexnormal.cast(),   9 * nface * size_of::<f32>()),
            (scene.flextexcoord.cast(), 6 * nface * size_of::<f32>()),
            (scene.skinvert.cast(),     3 * nskinvert * size_of::<f32>()),
            (scene.skinnormal.cast(),   3 * nskinvert * size_of::<f32>()),
        ];
        for (pointer, bytes) in buffers {
            if !pointer.is_null() && bytes != 0 {
                // SAFETY: destination pointer is non-null and bytes > 0.
                unsafe { ptr::write_bytes(pointer, 0, bytes); }
            }
        }

        Self {
            ffi: scene, layout, nflexedge: model_ffi.nflexedge, nflexvert: model_ffi.nflexvert,
            nskinvert: model_ffi.nskinvert,
            nmat: model_ffi.nmat,
            ntex: model_ffi.ntex,
        }
    }

    /// Reports whether `model` has the [`MjModelLayout`] of the model that created this scene.
    pub fn is_compatible_with_model(&self, model: &MjModel) -> bool {
        self.layout == *model.layout()
    }

    /// Reports whether `other` and this scene were created for models with an equal
    /// [`MjModelLayout`] and have an equal number of allocated faces for each flex.
    ///
    /// A geom that moves between two scenes keeps its `objid`, which the renderer uses as an
    /// unchecked index into the destination scene's flex and skin arrays.
    pub fn is_compatible_with_scene(&self, other: &MjvScene) -> bool {
        self.layout == other.layout && self.flexfacenum() == other.flexfacenum()
    }

    /// Panics if `model` is not compatible with the model used to create the scene.
    fn assert_compatible(&self, model: &MjModel) {
        assert!(self.is_compatible_with_model(model), "the model is not compatible with the scene");
    }

    /// Checks that `geom`'s parameters don't make [`MjvScene::render`] read out of bounds.
    fn check_geom(&self, geom: &MjvGeom) -> Result<(), MjSceneError> {
        let MjvGeom { type_, matid, texid, objid, dataid, size, .. } = *geom;

        // Negative means none.
        if MjtSize::from(matid) >= self.nmat {
            return Err(MjSceneError::IndexOutOfBounds { kind: "matid", id: matid, upper: self.nmat as usize });
        }
        if MjtSize::from(texid) >= self.ntex {
            return Err(MjSceneError::IndexOutOfBounds { kind: "texid", id: texid, upper: self.ntex as usize });
        }

        // The label must end with NUL.
        if !geom.label.contains(&0) {
            let len = geom.label.len();
            return Err(MjSceneError::LabelTooLong { len, capacity: len - 1 });
        }

        if type_ == MjtGeom::mjGEOM_FLEX as i32 {
            if !(0..self.ffi.nflex).contains(&objid) {
                return Err(MjSceneError::IndexOutOfBounds { kind: "objid", id: objid, upper: self.ffi.nflex as usize });
            }
            // When dataid >= 0, size[1] is the first face and size[2] is the number of faces.
            if dataid >= 0 {
                let (start, count) = (f64::from(size[1]), f64::from(size[2]));
                let nface = f64::from(self.flexfacenum()[objid as usize]);
                let invalid_index = |kind, value: f64, max: f64| {
                    if value.is_nan() {
                        return MjSceneError::NanIndex { kind };
                    }
                    // Round away from the valid range, otherwise -0.5 would be reported as 0.
                    let id = if value < 0.0 { value.floor() } else { value.ceil() } as i32;
                    MjSceneError::IndexOutOfBounds { kind, id, upper: max as usize + 1 }
                };

                // NaN is also refused.
                if !(0.0..=nface).contains(&start) {
                    return Err(invalid_index("size[1]", start, nface));
                }
                let max_count = nface - start;
                if !(0.0..=max_count).contains(&count) {
                    return Err(invalid_index("size[2]", count, max_count));
                }
            }
        } else if type_ == MjtGeom::mjGEOM_SKIN as i32 && !(0..self.ffi.nskin).contains(&objid) {
            return Err(MjSceneError::IndexOutOfBounds { kind: "objid", id: objid, upper: self.ffi.nskin as usize });
        }

        Ok(())
    }

    /// Panics if the `frustum_near` of a scene camera is not positive, as in a new scene.
    fn assert_valid_cameras(&self) {
        assert!(
            self.ffi.camera.iter().all(|camera| f64::from(camera.frustum_near) >= mjMINVAL),
            "the scene has no valid cameras, please update the scene first"
        );
    }

    /// Updates the scene from the current simulation state in `data`.
    ///
    /// The `catmask` parameter controls which geom categories are included
    /// (e.g., [`MjtCatBit::mjCAT_ALL`] for everything, or a bitwise OR of
    /// [`MjtCatBit::mjCAT_STATIC`], [`MjtCatBit::mjCAT_DYNAMIC`], [`MjtCatBit::mjCAT_DECOR`]).
    ///
    /// The call resets `ngeom` to 0, so it drops every geom that [`MjvScene::create_geom`] added;
    /// create such geoms after the update. Unless `cam` is of type
    /// [`MjtCamera::mjCAMERA_USER`], it also overwrites the scene cameras and clears
    /// `enabletransform`, and it moves `cam.lookat` onto the tracked body for a tracking camera.
    ///
    ///
    /// # Panics
    /// - Panics if `cam`'s selection ID (which is dependent on type) is out of range.
    /// - Panics if `cam.type_` is not a [`MjtCamera`] value.
    /// - Panics if `cam` is of type [`MjtCamera::mjCAMERA_USER`], the headlight of the model is
    ///   active but scene's cameras are invalid.
    /// - Panics if `data` was created from a model that is not compatible with this scene
    ///   (see [`MjvScene::is_compatible_with_model`]).
    /// - Panics if `perturb.select` is out of range (greater than or equal to the number of
    ///   bodies) for the model in `data`.
    pub fn update_with_catmask<M: ModelType>(
        &mut self, data: &mut MjData<M>, opt: &MjvOption, perturb: &MjvPerturb,
        cam: &mut MjvCamera, catmask: i32,
    ) {
        self.assert_compatible(data.model());

        if cam.type_ == MjtCamera::mjCAMERA_USER as i32 {
            if data.model().vis().headlight.active != 0 {
                self.assert_valid_cameras();
            }
        } else {
            cam.assert_valid(data.model());
        }
        if cam.type_ == MjtCamera::mjCAMERA_TRACKING as i32 {
            let nbody = data.model().nbody();
            assert!(
                cam.trackbodyid >= 0 && i64::from(cam.trackbodyid) < nbody,
                "tracked body id {} is out of range for a model with {nbody} bodies", cam.trackbodyid
            );
        }

        // MuJoCo does no bound checking for pert->select, thus invalid IDs leads to out-of-bound reads.
        assert!((perturb.select as MjtSize) < data.model().nbody(), "selected perturbated body ID is outside the valid range");

        unsafe {
            mjv_updateScene(
                data.model().ffi(), data.ffi_mut(), opt, perturb,
                cam, catmask, self.ffi.as_mut()
            );
        }
    }

    /// Updates the scene from the current simulation state in `data`, including all geom categories.
    ///
    /// This is equivalent to calling [`update_with_catmask`](Self::update_with_catmask) with
    /// [`MjtCatBit::mjCAT_ALL`].
    ///
    /// # Panics
    /// Panics under the same conditions as [`update_with_catmask`](Self::update_with_catmask).
    pub fn update<M: ModelType>(&mut self, data: &mut MjData<M>, opt: &MjvOption, perturb: &MjvPerturb, cam: &mut MjvCamera) {
        self.update_with_catmask(data, opt, perturb, cam, MjtCatBit::mjCAT_ALL as i32);
    }

    /// Creates a new [`MjvGeom`] in this scene, returning a mutable reference to it.
    /// The geom reference is valid for the duration of the `&mut self` borrow.
    ///
    /// # Safety
    /// The caller must keep the returned geom's `matid`, `texid` and, on a flex or a skin geom,
    /// `objid` below the count of the model that the rendering context was created for (`matid`
    /// and `texid` also accept `-1` for none). The renderer reads all three as unchecked indices
    /// into the context and the scene arrays, so a larger value makes [`MjvScene::render`] read
    /// out of bounds. A flex or a skin geom needs its own `objid`: the geom starts at `-1`, which
    /// indexes neither array. A flex geom with a non-negative `dataid` must also keep
    /// `size[1]..size[1] + size[2]` inside the face range of its flex. The `label` must stay
    /// NUL-terminated ([`MjvGeom::set_label`] ensures this).
    ///
    /// # Panics
    /// Panics when `ngeom >= maxgeom` (the scene's geom buffer is full).
    ///
    /// Use [`MjvScene::try_create_geom`] for a fallible alternative.
    pub unsafe fn create_geom(
        &mut self, geom_type: MjtGeom, size: Option<[MjtNum; 3]>,
        pos: Option<[MjtNum; 3]>, mat: Option<[MjtNum; 9]>, rgba: Option<[f32; 4]>
    ) -> &mut MjvGeom {
        // SAFETY: the caller upholds the contract of `try_create_geom`.
        unsafe { self.try_create_geom(geom_type, size, pos, mat, rgba) }
            .expect("create_geom failed: scene full")
    }

    /// Fallible version of [`MjvScene::create_geom`].
    ///
    /// # Safety
    /// The caller upholds the same contract as in [`MjvScene::create_geom`].
    ///
    /// # Errors
    /// Returns [`MjSceneError::SceneFull`] when `ngeom >= maxgeom`.
    pub unsafe fn try_create_geom(
        &mut self, geom_type: MjtGeom, size: Option<[MjtNum; 3]>,
        pos: Option<[MjtNum; 3]>, mat: Option<[MjtNum; 9]>, rgba: Option<[f32; 4]>
    ) -> Result<&mut MjvGeom, MjSceneError> {
        if self.ffi.ngeom >= self.ffi.maxgeom {
            return Err(MjSceneError::SceneFull { capacity: self.ffi.maxgeom });
        }

        let size_ptr = size.as_ref().map_or(ptr::null(), |x| x);
        let pos_ptr  = pos.as_ref().map_or(ptr::null(), |x| x);
        let mat_ptr  = mat.as_ref().map_or(ptr::null(), |x| x);
        let rgba_ptr = rgba.as_ref().map_or(ptr::null(), |x| x);

        // SAFETY: ngeom < maxgeom guarantees we are within the allocated buffer.
        // `p_geom` is non-null because mjv_makeScene allocated it.
        unsafe {
            let p_geom = self.ffi.geoms.add(self.ffi.ngeom as usize);
            p_geom.write(MjvGeom { segid: self.ffi.ngeom, ..Default::default() });
            mjv_initGeom(p_geom, geom_type as i32, size_ptr, pos_ptr, mat_ptr, rgba_ptr);
            self.ffi.ngeom += 1;
            Ok(&mut *p_geom)
        }
    }

    /// Appends user geoms ([`MjvGeom`]) to the scene.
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
    pub fn copy_user_geoms(&mut self, geoms: &[MjvGeom]) -> Result<(), MjSceneError> {
        let max_geom = self.ffi.maxgeom as usize;
        let scene_n_geoms = self.ffi.ngeom as usize;
        let length_to_copy = geoms.len().min(max_geom - scene_n_geoms);

        // Like MuJoCo, warn only once per scene, otherwise each render would log.
        if length_to_copy < geoms.len() && self.ffi.status == 0 {
            self.ffi.status = 1;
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
            self.check_geom(geom)?;
        }

        // SAFETY: 0 < length_to_copy <= maxgeom - ngeom.
        // Target buffer is part of the scene, thus no overlap can occur.
        unsafe {
            ptr::copy_nonoverlapping(geoms.as_ptr(), self.ffi.geoms.add(scene_n_geoms), length_to_copy);
        }
        self.ffi.ngeom += length_to_copy as i32;
        Ok(())
    }

    /// Clears the created geoms.
    pub fn clear_geom(&mut self) {
        self.ffi.ngeom = 0;
    }

    /// Removes the last geom from the scene.
    /// Does nothing if the scene contains no geoms.
    pub fn pop_geom(&mut self) {
        if self.ffi.ngeom == 0 {
            return;
        }

        self.ffi.ngeom -= 1;
    }

    /// Renders the scene into the buffer that `context` currently targets. This does not
    /// automatically make the OpenGL context current.
    ///
    /// # Panics
    /// - Panics if `context` was created from a model whose [`MjModelLayout`] differs from that of
    ///   the scene.
    /// - Panics if the scene has no valid cameras when geoms are present and the viewport is
    ///   non-zero-sized  (see [`MjvScene::update`]).
    pub fn render(&mut self, viewport: &MjrRectangle, context: &MjrContext){
        // mjr_render indexes fixed and per-model context arrays (materials, textures, skin VBOs)
        // with ids taken from the scene's model.
        assert!(
            self.layout == context.layout,
            "the context was created for a model with a different layout"
        );
        if self.ffi.ngeom > 0 && viewport.width > 0 && viewport.height > 0 {
            self.assert_valid_cameras();
        }
        unsafe {
            mjr_render(*viewport, self.ffi_mut(), context.ffi());
        }
    }

    /// Returns the selection point based on a mouse click.
    /// Wraps [`mjv_select`].
    ///
    /// `aspect_ratio` is the viewport width divided by its height. `relx` and `rely` are the cursor
    /// position as fractions of the viewport in `[0, 1]`, measured from the left and bottom edges.
    ///
    /// # Panics
    /// - Panics if `data` was created from a model that is not compatible with this scene
    ///   (see [`MjvScene::is_compatible_with_model`]).
    /// - Panics if the scene has no valid cameras (see [`MjvScene::update`]).
    pub fn find_selection<M: ModelType>(
        &self, data: &mut MjData<M>, option: &MjvOption,
        aspect_ratio: MjtNum, relx: MjtNum, rely: MjtNum,
    ) -> SceneSelection {
        self.assert_compatible(data.model());
        self.assert_valid_cameras();
        let (mut geom_id, mut flex_id, mut skin_id) = (-1 , -1, -1);
        let mut selpnt = [0.0; 3];
        let body_id = unsafe {
            mjv_select(
                data.model().ffi(), data.ffi(), option,
                aspect_ratio, relx, rely, self.ffi(), &mut selpnt,
                &mut geom_id, &mut flex_id, &mut skin_id
            )
        };
        let to_opt = |v| if v >= 0 { Some(v as usize) } else { None };
        SceneSelection { body_id: to_opt(body_id), geom_id: to_opt(geom_id), flex_id: to_opt(flex_id), skin_id: to_opt(skin_id), point: selpnt }
    }

    /// Reference to the wrapped FFI struct.
    pub fn ffi(&self) -> &mjvScene {
        &self.ffi
    }

    /// Mutable reference to the wrapped FFI struct.
    ///
    /// # Safety
    /// Modifying the underlying FFI struct directly can break the invariants
    /// upheld by the `mujoco-rs` wrappers and cause undefined behavior.
    pub unsafe fn ffi_mut(&mut self) -> &mut mjvScene {
        &mut self.ffi
    }
}

/// Array slices.
impl MjvScene {
    // Scalar length arrays
    array_slice_dyn! {
        probe = probe_dynamic_arrays;
        (mut = unsafe) flexedge: &[[i32; 2] [force]; "flex edge data"; nflexedge],
        flexvert: &[[f32; 3] [force]; "flex vertices"; nflexvert],
        skinvert: &[[f32; 3] [force]; "skin vertex data"; nskinvert],
        skinnormal: &[[f32; 3] [force]; "skin normal data"; nskinvert],
        (mut = unsafe) geoms: &[MjvGeom; "buffer for geoms"; ffi.ngeom],
        geomorder: &[i32; "buffer for ordering geoms by distance to camera"; ffi.ngeom],
        (mut = unsafe) flexedgeadr: &[i32; "address of flex edges"; ffi.nflex],
        (mut = unsafe) flexedgenum: &[i32; "number of edges in flex"; ffi.nflex],
        (mut = unsafe) flexvertadr: &[i32; "address of flex vertices"; ffi.nflex],
        (mut = unsafe) flexvertnum: &[i32; "number of vertices in flex"; ffi.nflex],
        (mut = unsafe) flexfaceadr: &[i32; "address of flex faces"; ffi.nflex],
        (mut = unsafe) flexfacenum: &[i32; "number of flex faces allocated"; ffi.nflex],
        (mut = unsafe) flexfaceused: &[i32; "number of flex faces currently in use"; ffi.nflex],
        (mut = unsafe) skinfacenum: &[i32; "number of faces in skin"; ffi.nskin],
        (mut = unsafe) skinvertadr: &[i32; "address of skin vertices"; ffi.nskin],
        (mut = unsafe) skinvertnum: &[i32; "number of vertices in skin"; ffi.nskin],
        lights: as_ptr as_mut_ptr &[MjvLight; "buffer for lights"; ffi.nlight]
    }

    // Arrays whose size is obtained via sum:
    // (multiplier; length array; length array length)
    //   => length = multiplier * sum(length_array)
    array_slice_dyn! {
        summed {
            flexface: &[f32; "flex faces vertices"; [9; (ffi.flexfacenum); (ffi.nflex)]],
            flexnormal: &[f32; "flex face normals"; [9; (ffi.flexfacenum); (ffi.nflex)]],
            flextexcoord: &[f32; "flex face texture coordinates"; [6; (ffi.flexfacenum); (ffi.nflex)]]
        }
    }
}

/// Rejects a scene scale that MuJoCo refuses when it converts from room to model space.
fn check_scale(scale: f32) -> Result<(), MjSceneError> {
    // NaN passes, because MuJoCo accepts it.
    if f64::from(scale) < mjMINVAL {
        return Err(MjSceneError::ScaleTooSmall);
    }
    Ok(())
}

/// Public API getters / setters / builders.
impl MjvScene {
    getter_setter! {get, [
        [ffi] maxgeom: i32; "size of allocated geom buffer.";
        [ffi] ngeom: i32; "number of geoms currently in buffer.";
        [ffi] nflex: i32; "number of flexes.";
        [ffi] nskin: i32; "number of skins.";
        [ffi] nlight: i32; "number of lights currently in buffer.";
        [ffi] status: i32; "status; 0: ok, 1: geoms exhausted, warning issued.";
    ]}

    getter_setter! {get, [
        [ffi] flexvertopt: bool; "copy of mjVIS_FLEXVERT mjvOption flag.";
        [ffi] flexedgeopt: bool; "copy of mjVIS_FLEXEDGE mjvOption flag.";
        [ffi] flexfaceopt: bool; "copy of mjVIS_FLEXFACE mjvOption flag.";
        [ffi] flexskinopt: bool; "copy of mjVIS_FLEXSKIN mjvOption flag.";
    ]}

    getter_setter! {with, get, set, [
        [ffi, ffi_mut] stereo: MjtStereo [force]; "stereoscopic rendering.";
    ]}

    getter_setter! {with, get, set, [
        [ffi, ffi_mut] scale: f32 { check_scale, "[`MjSceneError::ScaleTooSmall`] when the scale is below `mjMINVAL`" } => MjSceneError; "model scaling.";
        [ffi, ffi_mut] framewidth: i32; "frame pixel width; 0: disable framing.";
    ]}

    getter_setter! {with, get, set, [
        [ffi, ffi_mut] enabletransform: bool; "enable model transformation.";
    ]}

    getter_setter! {with, get, [
        [ffi, ffi_mut] camera: &[MjvGLCamera; 2]; "left and right camera.";
        [ffi, ffi_mut] translate: &[f32; 3]; "model translation.";
        [ffi, ffi_mut] rotate: &[f32; 4]; "model quaternion rotation.";
        [ffi, ffi_mut] framergb: &[f32; 3]; "frame color.";
    ]}

    getter_setter! {get, [
        [ffi, ffi_mut] flags: &[MjtByte; MjtRndFlag::mjNRNDFLAG as usize]; "rendering flags (indexed by mjtRndFlag).";
    ]}
}


impl Drop for MjvScene {
    fn drop(&mut self) {
        // SAFETY: self.ffi is a valid initialized MjvScene; called exactly once in Drop.
        unsafe {
            mjv_freeScene(self.ffi.as_mut());
        }
    }
}

// SAFETY: MjvScene exclusively owns the Box<mjvScene> and every buffer that mjv_makeScene
// allocated for it (geoms, geomorder, the flex and skin arrays), all of which mjv_freeScene
// releases in Drop, so no aliasing with other threads is possible. All mutation requires
// &mut self, so &MjvScene sharing across threads is safe.
unsafe impl Send for MjvScene {}
unsafe impl Sync for MjvScene {}

#[cfg(test)]
mod tests {
    use super::*;

    const EXAMPLE_MODEL: &str = "
    <mujoco>
    <worldbody>
        <light ambient=\"0.2 0.2 0.2\"/>
        <body name=\"ball\">
            <geom name=\"green_sphere\" pos=\".2 .2 .2\" size=\".1\" rgba=\"0 1 0 1\"/>
            <joint type=\"free\"/>
        </body>

        <geom name=\"floor\" type=\"plane\" size=\"10 10 1\" euler=\"5 0 0\"/>

    </worldbody>
    </mujoco>
    ";

    /* Tests setup */
    fn load_model() -> MjModel {
        MjModel::from_xml_string(EXAMPLE_MODEL).unwrap()
    }


    /// The three bodies are the same in both models, so `mjCModel::Signature` is the same; only
    /// the number of flex vertices differs, and that number sizes `mjvScene::flexvert`.
    fn flex_model(flex_attributes: &str) -> MjModel {
        let xml = format!(
            "<mujoco><worldbody>\
<body name='v0' pos='0 0 0'><freejoint/><geom size='0.01'/></body>\
<body name='v1' pos='0.1 0 0'><freejoint/><geom size='0.01'/></body>\
<body name='v2' pos='0.2 0 0'><freejoint/><geom size='0.01'/></body>\
</worldbody><deformable>\
<flex {flex_attributes}><edge damping='1'/></flex>\
</deformable></mujoco>"
        );
        MjModel::from_xml_string(&xml).unwrap()
    }

    /// `mjv_makeScene` allocates the flex vertex and face buffers with `mju_malloc` and never
    /// writes them, so a fresh scene must not expose that memory through its safe accessors.
    #[test]
    fn test_new_scene_zeroes_the_uninitialized_flex_buffers() {
        let model = flex_model(
            "name='f' dim='2' body='v0 v1 v2' vertex='0 0 0 0 0 0 0 0 0' element='0 1 2'"
        );
        let scene = MjvScene::new(&model, 100);

        // An all-zero test over an empty slice would pass for the wrong reason.
        assert!(!scene.flexvert().is_empty(), "the model must allocate flex vertices");
        assert!(!scene.flexface().is_empty(), "the model must allocate flex faces");

        assert!(scene.flexvert().iter().all(|vertex| *vertex == [0.0; 3]));
        assert!(scene.flexface().iter().all(|face| *face == [0.0; 9]));
        assert!(scene.flexnormal().iter().all(|normal| *normal == [0.0; 9]));
        assert!(scene.flextexcoord().iter().all(|texcoord| *texcoord == [0.0; 6]));
        assert!(scene.flexfaceused().iter().all(|used| *used == 0));
    }

    /// `mjv_makeScene` allocates `geomorder` with `mju_malloc`, and only `mjr_render` writes it,
    /// and then only the transparent prefix. An updated but unrendered scene must therefore not
    /// expose that memory through its safe accessor.
    #[test]
    fn test_new_scene_zeroes_the_geom_order_buffer() {
        let model = load_model();
        let mut scene = MjvScene::new(&model, 100);
        let mut data = model.make_data();
        let (opt, pert) = (MjvOption::default(), MjvPerturb::default());
        let mut camera = MjvCamera::default();
        scene.update(&mut data, &opt, &pert, &mut camera);

        // An all-zero test over an empty slice would pass for the wrong reason.
        assert!(!scene.geomorder().is_empty(), "the update must add geoms");
        assert!(scene.geomorder().iter().all(|order| *order == 0));
    }

    /// A fixed camera whose id is out of range for the model must panic in `frame` instead of
    /// triggering an out-of-bounds read in MuJoCo's `mjv_cameraFrame` (which indexes
    /// `cam_xpos`/`cam_xmat` by `fixedcamid` without bounds checks).
    #[test]
    #[should_panic(expected = "out of range")]
    fn test_camera_frame_fixed_id_out_of_range_panics() {
        let model = load_model();          // EXAMPLE_MODEL defines no <camera>, so ncam == 0
        let data = model.make_data();
        let camera = MjvCamera::new_fixed(0);  // fixedcamid = 0, but ncam = 0 -> out of range
        let _ = camera.frame(&data);
    }

    /// An id above `i32::MAX` must panic, not wrap to a valid camera or body id.
    #[test]
    #[cfg(target_pointer_width = "64")]
    fn test_camera_id_above_i32_panics() {
        for set in [|c: &mut MjvCamera| c.fix(1 << 32), |c: &mut MjvCamera| c.track(1 << 32)] {
            let mut camera = MjvCamera::new_user();
            assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| set(&mut camera))).is_err());
        }
    }

    /// A tracking camera whose body id is out of range must panic in `frame` instead of triggering
    /// an out-of-bounds read in MuJoCo's `mjv_cameraFrame`, which indexes `subtree_com` by
    /// `trackbodyid` after testing only `trackbodyid >= 0`.
    #[test]
    #[should_panic(expected = "out of range")]
    fn test_camera_frame_tracking_id_out_of_range_panics() {
        let model = load_model();          // nbody == 2 (world + "ball")
        let data = model.make_data();
        let camera = MjvCamera::new_tracking(9999);
        let _ = camera.frame(&data);
    }

    /// `mjv_initPerturb` scales `localmass` by `flex_edgenum[flexselect]` after testing only that
    /// the id is not negative, so the wrapper must reject an out-of-range flex id.
    #[test]
    #[should_panic(expected = "out of range for a model with")]
    fn test_perturb_start_flexselect_out_of_range_panics() {
        let model = load_model();
        let mut data = model.make_data();
        let scene = MjvScene::new(&model, 100);
        let mut pert = MjvPerturb { select: 1, flexselect: 1_000_000, ..Default::default() };
        pert.start(MjtPertBit::mjPERT_TRANSLATE, &mut data, &scene);
    }

    /// `mjv_initGeom` leaves `objtype`, `objid`, `category` and `segid` unwritten over the
    /// uninitialized buffer, and the renderer indexes the skin and flex arrays by `objid`, so a
    /// created geom must start with the "none" ids and with `segid` set to its own index.
    #[test]
    fn test_create_geom_fields_initialized() {
        const N_GEOM: usize = 8;

        let model = load_model();
        let mut scene = MjvScene::new(&model, N_GEOM);

        // Dirty every slot first, so that reusing them proves the assignment rather than relying
        // on whatever the allocator happened to leave behind.
        // SAFETY: the scene is never rendered, so the dirty ids below stay unread.
        for _ in 0..N_GEOM {
            let geom = unsafe { scene.create_geom(MjtGeom::mjGEOM_SPHERE, None, None, None, None) };
            geom.objid = 12345;
            geom.objtype = 678;
            geom.category = 9;
        }
        scene.clear_geom();

        for i in 0..N_GEOM {
            let geom = unsafe { scene.create_geom(MjtGeom::mjGEOM_SPHERE, None, None, None, None) };
            assert_eq!(
                (geom.objtype, geom.objid, geom.category),
                (MjtObj::mjOBJ_UNKNOWN as i32, -1, MjtCatBit::mjCAT_DECOR as i32)
            );
            assert_eq!(geom.segid, i as i32);
        }
    }

    #[test]
    fn test_scene_geom_pop() {
        const N_GEOM: usize = 10;
        const N_GEOM_POP: usize = 11;

        let model = load_model();
        let mut scene = MjvScene::new(&model, 1000);

        // SAFETY: the test never writes a material, texture or object id.
        for _ in 0..N_GEOM {
            unsafe { scene.create_geom(MjtGeom::mjGEOM_SPHERE, None, None, None, None) };
        }

        assert_eq!(scene.geoms().len(), N_GEOM);

        for _ in 0..N_GEOM_POP {
            scene.pop_geom();
        }

        assert_eq!(scene.geoms().len(), 0);
    }

    #[test]
    fn test_figure() {
        let mut fig = MjvFigure::new_boxed();
        let plot = 0;

        // Initially empty
        assert!(fig.empty(plot));
        assert_eq!(fig.pop_front(plot), None);
        assert_eq!(fig.pop_back(plot), None);

        // Push two points
        fig.push(plot, 1.0, 2.0).unwrap();
        fig.push(plot, 3.0, 4.0).unwrap();

        assert!(!fig.empty(plot));

        // Pop from front (FIFO)
        let first = fig.pop_front(plot);
        assert_eq!(first, Some((1.0, 2.0)));

        // Pop from back (LIFO on remaining element)
        let last = fig.pop_back(plot);
        assert_eq!(last, Some((3.0, 4.0)));

        // Now empty again
        assert!(fig.empty(plot));
        assert_eq!(fig.pop_front(plot), None);
        assert_eq!(fig.pop_back(plot), None);
    }

    /// Tests that `create_geom` returns `SceneFull` when the scene capacity is exhausted.
    #[test]
    fn test_scene_full_error() {
        let model = load_model();
        let mut scene = MjvScene::new(&model, 2);

        // SAFETY: the test never writes a material, texture or object id.
        unsafe {
            // Fill to capacity
            scene.create_geom(MjtGeom::mjGEOM_SPHERE, None, None, None, None);
            scene.create_geom(MjtGeom::mjGEOM_SPHERE, None, None, None, None);
        }

        // Next should fail
        let err = unsafe { scene.try_create_geom(MjtGeom::mjGEOM_SPHERE, None, None, None, None) }
            .unwrap_err();
        assert!(matches!(err, MjSceneError::SceneFull { capacity: 2 }));
    }

    /// Tests `set_label` boundary: too-long label returns `LabelTooLong`,
    /// max-length label succeeds with roundtrip.
    #[test]
    fn test_geom_label_boundary() {
        let model = load_model();
        let mut scene = MjvScene::new(&model, 10);
        // SAFETY: the test never writes a material, texture or object id.
        let geom = unsafe { scene.create_geom(MjtGeom::mjGEOM_BOX, None, None, None, None) };

        // Determine capacity (buffer len - 1 for NUL)
        let capacity = geom.label.len() - 1;

        // Max-length label should succeed
        let max_label: String = "A".repeat(capacity);
        geom.set_label(&max_label).unwrap();
        assert_eq!(geom.label(), max_label);

        // One byte too long should fail
        let too_long: String = "B".repeat(capacity + 1);
        let err = geom.set_label(&too_long).unwrap_err();
        assert!(matches!(err, MjSceneError::LabelTooLong { .. }));

        // Empty label should work
        geom.set_label("").unwrap();
        assert_eq!(geom.label(), "");
    }

    /// Tests `push` returns `FigureBufferFull` at capacity,
    /// and push succeeds after `pop_back` frees a slot.
    #[test]
    fn test_figure_push_overflow() {
        let mut fig = MjvFigure::new_boxed();
        let plot = 0;
        let capacity = fig.linedata[plot].len() / 2;

        // Fill to capacity
        for i in 0..capacity {
            fig.push(plot, i as f32, i as f32).unwrap();
        }
        assert!(fig.full(plot));

        // Next push should fail
        let err = fig.push(plot, 0.0, 0.0).unwrap_err();
        assert!(matches!(err, MjSceneError::FigureBufferFull { plot_index: 0, .. }));

        // Pop one element, then push should succeed again
        fig.pop_back(plot);
        assert!(!fig.full(plot));
        fig.push(plot, 99.0, 99.0).unwrap();
        assert!(fig.full(plot));
    }

    /// A negative `linepnt`, which safe code can write because the field is public, must read as
    /// an empty plot in `set_at`, exactly as the pop and cut methods already treat it.
    #[test]
    fn test_figure_set_at_negative_linepnt() {
        let mut fig = MjvFigure::new_boxed();
        let plot = 0;
        fig.push(plot, 1.0, 2.0).unwrap();
        fig.linepnt[plot] = -1;

        let err = fig.set_at(plot, 5, 3.0, 4.0).unwrap_err();
        assert!(matches!(err, MjSceneError::FigureIndexOutOfBounds { current_len: 0, .. }), "{err:?}");
        // The rejected call must not have written anything.
        assert_eq!(fig.linedata[plot][10], 0.0);
    }

    /// Drives the generated sanitizer probes over every dynamic array of [`MjvScene`], first on a
    /// fresh scene and then after an update has filled the geom buffer.
    #[test]
    fn test_probe_dynamic_arrays_stays_in_bounds() {
        let model = load_model();
        let mut data = model.make_data();
        data.forward();

        let mut scene = MjvScene::new(&model, 1000);
        scene.probe_dynamic_arrays();

        let (opt, perturb) = (MjvOption::default(), MjvPerturb::default());
        let mut camera = MjvCamera::default();
        scene.update(&mut data, &opt, &perturb, &mut camera);
        assert!(scene.ffi().ngeom > 0, "the update must add geoms for the probe to mean anything");
        scene.probe_dynamic_arrays();

        // SAFETY: MjvScene::new zeroes every buffer mjv_makeScene leaves untouched.
        unsafe { scene.probe_dynamic_arrays_unsafe() };
    }

    /// Tests whether scene skips copying geoms after its geom buffer is full.
    /// Also tests whether geoms are appended instead of overwritten.
    #[test]
    fn test_copy_user_geoms_skips_overflow() {
        let mut scene = MjvScene::new(&load_model(), 3);
        let geoms = [1, 2, 3, 4].map(|segid| MjvGeom { segid, ..Default::default() });

        scene.copy_user_geoms(&geoms[..1]).unwrap();
        scene.copy_user_geoms(&geoms[1..]).unwrap();  // should append
        assert_eq!(scene.geoms().iter().map(|geom| geom.segid).collect::<Vec<_>>(), [1, 2, 3]);
        assert_eq!(scene.ffi().status, 1);  // prevents the warning from repeating on each render.
        scene.copy_user_geoms(&geoms).unwrap();  // should not copy anything, considering we're full.
        assert_eq!(scene.ngeom(), 3);
    }
}
