//! Commonly used items.
//!
//! The prelude contains the items that most programs name and the traits whose methods they call.
//! Import the rest from the module that owns it, for example
//! [`wrappers::mj_model`](crate::wrappers::mj_model).
pub use crate::wrappers::mj_editing::{
    MjSpec, MjsBody, SpecElement, SpecItem, SpecObject, UserValued, Attach, FrameChild,
};
pub use crate::logging::install_logging_hook;
pub use crate::wrappers::mj_model::MjModel;
pub use crate::wrappers::mj_data::MjData;

#[cfg(feature = "renderer")]
pub use crate::renderer::MjRenderer;

#[cfg(feature = "viewer")]
pub use crate::viewer::MjViewer;

/* Deprecated paths */
use crate::wrappers::{mj_editing, deprecated_aliases};
use crate::error;

#[cfg(feature = "viewer")]
use crate::viewer;

#[cfg(feature = "renderer")]
use crate::renderer;

#[expect(deprecated, reason = "the old paths stay available until their removal")]
pub use crate::wrappers::{
    SceneSelection, MjtCatBit, MjtPertBit, MjtStereo, MjvPerturb, MjvGLCamera, MjrCamera,
    MjvLight, MjvFigure, MjtGridPos, MjtFramebuffer, MjtDepthMap, MjtFont, MjrRectangle,
    MjrContext, MjPluginLibraryLoadCallback, MjtProjection, MjtCamLight, MjtLightType,
    MjtTextureRole, MjtColorSpace, MjtLRMode, MjtCubeFace, MjtTendon, MjtTendonRef, MjtWrap,
    MjtCtrlChart, MjtCtrlInput, MjtDataType, MjtConDataField, MjtSameFrame, MjtSleepPolicy,
    MjtFlexSelf, MjtFricMix, MjtSolMix, MjtSDFType, MjtRayDataField, MjtCamOutBit, MjModelLayout,
    MjActuatorModelInfo, MjBodyModelInfo, MjCameraModelInfo, MjEqualityModelInfo,
    MjExcludeModelInfo, MjGeomModelInfo, MjHfieldModelInfo, MjJointModelInfo, MjLightModelInfo,
    MjMaterialModelInfo, MjMeshModelInfo, MjNumericModelInfo, MjPairModelInfo, MjSensorModelInfo,
    MjSiteModelInfo, MjSkinModelInfo, MjTendonModelInfo, MjTextureModelInfo, MjTupleModelInfo,
    MjKeyModelInfo, MjActuatorModelView, MjActuatorModelViewMut, MjBodyModelView,
    MjBodyModelViewMut, MjCameraModelView, MjCameraModelViewMut, MjEqualityModelView,
    MjEqualityModelViewMut, MjExcludeModelView, MjExcludeModelViewMut, MjGeomModelView,
    MjGeomModelViewMut, MjHfieldModelView, MjHfieldModelViewMut, MjJointModelView,
    MjJointModelViewMut, MjLightModelView, MjLightModelViewMut, MjMaterialModelView,
    MjMaterialModelViewMut, MjMeshModelView, MjMeshModelViewMut, MjNumericModelView,
    MjNumericModelViewMut, MjPairModelView, MjPairModelViewMut, MjSensorModelView,
    MjSensorModelViewMut, MjSiteModelView, MjSiteModelViewMut, MjSkinModelView,
    MjSkinModelViewMut, MjTendonModelView, MjTendonModelViewMut, MjTextureModelView,
    MjTextureModelViewMut, MjTupleModelView, MjTupleModelViewMut, MjKeyModelView,
    MjKeyModelViewMut, MjtConstraint, MjtConstraintState, MjtWarning, MjtTimer, MjtSleepState,
    MjActuatorDataView, MjActuatorDataViewMut, MjBodyDataView, MjBodyDataViewMut,
    MjCameraDataView, MjCameraDataViewMut, MjGeomDataView, MjGeomDataViewMut, MjJointDataView,
    MjJointDataViewMut, MjLightDataView, MjLightDataViewMut, MjSensorDataView,
    MjSensorDataViewMut, MjSiteDataView, MjSiteDataViewMut, MjTendonDataView,
    MjTendonDataViewMut, MjActuatorDataInfo, MjBodyDataInfo, MjCameraDataInfo, MjGeomDataInfo,
    MjJointDataInfo, MjLightDataInfo, MjSensorDataInfo, MjSiteDataInfo, MjTendonDataInfo,
    MjvScene, MjvCamera, MjvOption, MjvGeom, MjtCamera, MjtMouse, MjtLabel, MjtFrame, MjtVisFlag,
    MjtRndFlag, MjtFontScale, MjtLogLevel, MjtLogTopic, MjLogMessage, log_message, log_info,
    log_error, log_warning, MjLogConfig, log_config, set_log_config, MjOption, MjCache, MjBatch,
    MjBatchConfig, MjtState, MjtGeom, MjtObj, MjtObjBase, MjtSensor, MjtTrn, MjtDyn, MjtGain,
    MjtBias, MjtEq, MjtTexture, MjtTextureRoleBase, MjtStage, MjtIntegrator, MjtCone, MjtJacobian,
    MjtSolver, MjtDisableBit, MjtEnableBit, MjtJoint, MjtGeomBase, load_plugin_library,
    load_all_plugin_libraries,
};

// These two can not carry a deprecation.
pub use crate::wrappers::mj_editing::AttachTo;
pub use crate::wrappers::mj_model::traits;

deprecated_aliases!(mj_editing, "import it from `mujoco_rs::wrappers::mj_editing` instead", [
    MjtConflict, MjFlexcompConfig<'a>,
]);

deprecated_aliases!(error, "import it from `mujoco_rs::error` instead", [
    MjrContextError, MjPluginError, MjVfsError, MjModelError, MjSceneError, MjBatchError,
    MjEditError, MjDataError,
]);

#[cfg(any(feature = "viewer", feature = "renderer-winit-fallback"))]
deprecated_aliases!(error, "import it from `mujoco_rs::error` instead", [GlInitError]);

#[cfg(feature = "viewer")]
deprecated_aliases!(viewer, "import it from `mujoco_rs::viewer` instead", [MjViewerError]);

#[cfg(feature = "renderer")]
deprecated_aliases!(renderer, "import it from `mujoco_rs::renderer` instead", [RendererError]);

/// Deprecated path of [`set_log_handler`](crate::logging::set_log_handler).
///
/// # Safety
/// The caller upholds the contract of [`set_log_handler`](crate::logging::set_log_handler).
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::logging` instead")]
pub unsafe fn set_log_handler(handler: fn(&crate::wrappers::mj_logging::MjLogMessage)) {
    // SAFETY: the caller upholds the same contract.
    unsafe { crate::logging::set_log_handler(handler) }
}
