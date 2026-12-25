//! A set of wrappers around the MuJoCo types and functions.
//!
//! Import items from their respective modules. Some are available in the [`prelude`](crate::prelude).
use std::path::Path;

use crate::error::MjPluginError;

pub mod mj_visualization;
pub mod mj_statistic;
pub mod mj_rendering;
pub mod mj_auxiliary;
pub mod mj_primitive;
pub mod mj_logging;
pub mod mj_editing;
pub mod mj_option;
pub mod mj_plugin;
pub mod mj_cache;
pub mod mj_model;
pub mod mj_batch;
pub mod mj_data;

pub mod fun;

// Every other item belongs to one of the modules above. These three can not carry a deprecation.
pub use mj_editing::{SpecElement, SpecItem};
pub use mj_model::traits;

/// Declares deprecated aliases of types that `$module` owns.
macro_rules! deprecated_aliases {
    ($module:ident, $note:literal, [$($name:ident $(<$lifetime:lifetime>)?),* $(,)?]) => {
        $(
            #[doc = concat!("Deprecated path of [`", stringify!($name), "`](", stringify!($module), "::", stringify!($name), ").")]
            #[deprecated(since = "8.0.0", note = $note)]
            pub type $name$(<$lifetime>)? = $module::$name$(<$lifetime>)?;
        )*
    };
}
pub(crate) use deprecated_aliases;

/* Deprecated paths */
deprecated_aliases!(mj_visualization, "import it from `mujoco_rs::wrappers::mj_visualization` instead", [
    SceneSelection, MjtCatBit, MjtPertBit, MjtStereo, MjvPerturb, MjvGLCamera, MjrCamera,
    MjvLight, MjvFigure, MjvScene, MjvCamera, MjvOption, MjvGeom, MjtCamera, MjtMouse, MjtLabel,
    MjtFrame, MjtVisFlag, MjtRndFlag,
]);

deprecated_aliases!(mj_statistic, "import it from `mujoco_rs::wrappers::mj_statistic` instead", [
    MjWarningStat, MjTimerStat, MjSolverStat,
]);

deprecated_aliases!(mj_rendering, "import it from `mujoco_rs::wrappers::mj_rendering` instead", [
    MjtGridPos, MjtFramebuffer, MjtDepthMap, MjtFont, MjrRectangle, MjrContext,
    MjtFontScale,
]);

deprecated_aliases!(mj_auxiliary, "import it from `mujoco_rs::wrappers::mj_auxiliary` instead", [
    MjPreContact, MjfCollision, MjpResourceProvider, MjLROpt, MjVfs, MjVisual, MjStatistic,
    MjContact,
]);

deprecated_aliases!(mj_primitive, "import it from `mujoco_rs::wrappers::mj_primitive` instead", [
    MjtSize, MjtByte, MjtBool, MjtNum,
]);

deprecated_aliases!(mj_plugin, "import it from `mujoco_rs::wrappers::mj_plugin` instead", [
    MjPluginLibraryLoadCallback,
]);

deprecated_aliases!(mj_model, "import it from `mujoco_rs::wrappers::mj_model` instead", [
    MjtProjection, MjtCamLight, MjtLightType, MjtTextureRole, MjtColorSpace, MjtLRMode,
    MjtCubeFace, MjtTendon, MjtTendonRef, MjtWrap, MjtCtrlChart, MjtCtrlInput, MjtDataType,
    MjtConDataField, MjtSameFrame, MjtSleepPolicy, MjtFlexSelf, MjtFricMix, MjtSolMix,
    MjtSDFType, MjtRayDataField, MjtCamOutBit, MjModelLayout, MjActuatorModelInfo,
    MjBodyModelInfo, MjCameraModelInfo, MjEqualityModelInfo, MjExcludeModelInfo, MjGeomModelInfo,
    MjHfieldModelInfo, MjJointModelInfo, MjLightModelInfo, MjMaterialModelInfo, MjMeshModelInfo,
    MjNumericModelInfo, MjPairModelInfo, MjSensorModelInfo, MjSiteModelInfo, MjSkinModelInfo,
    MjTendonModelInfo, MjTextureModelInfo, MjTupleModelInfo, MjKeyModelInfo,
    MjActuatorModelView<'d>, MjActuatorModelViewMut<'d>, MjBodyModelView<'d>,
    MjBodyModelViewMut<'d>, MjCameraModelView<'d>, MjCameraModelViewMut<'d>,
    MjEqualityModelView<'d>, MjEqualityModelViewMut<'d>, MjExcludeModelView<'d>,
    MjExcludeModelViewMut<'d>, MjGeomModelView<'d>, MjGeomModelViewMut<'d>,
    MjHfieldModelView<'d>, MjHfieldModelViewMut<'d>, MjJointModelView<'d>,
    MjJointModelViewMut<'d>, MjLightModelView<'d>, MjLightModelViewMut<'d>,
    MjMaterialModelView<'d>, MjMaterialModelViewMut<'d>, MjMeshModelView<'d>,
    MjMeshModelViewMut<'d>, MjNumericModelView<'d>, MjNumericModelViewMut<'d>,
    MjPairModelView<'d>, MjPairModelViewMut<'d>, MjSensorModelView<'d>, MjSensorModelViewMut<'d>,
    MjSiteModelView<'d>, MjSiteModelViewMut<'d>, MjSkinModelView<'d>, MjSkinModelViewMut<'d>,
    MjTendonModelView<'d>, MjTendonModelViewMut<'d>, MjTextureModelView<'d>,
    MjTextureModelViewMut<'d>, MjTupleModelView<'d>, MjTupleModelViewMut<'d>, MjKeyModelView<'d>,
    MjKeyModelViewMut<'d>, MjModel, MjtJoint, MjtGeom, MjtGeomBase, MjtObj, MjtObjBase, MjtSensor,
    MjtTrn, MjtDyn, MjtGain, MjtBias, MjtEq, MjtTexture, MjtTextureRoleBase, MjtStage,
    MjtIntegrator, MjtCone, MjtJacobian, MjtSolver, MjtDisableBit, MjtEnableBit,
]);

deprecated_aliases!(mj_data, "import it from `mujoco_rs::wrappers::mj_data` instead", [
    MjtConstraint, MjtConstraintState, MjtWarning, MjtTimer, MjtSleepState, MjActuatorDataInfo,
    MjBodyDataInfo, MjCameraDataInfo, MjGeomDataInfo, MjJointDataInfo, MjLightDataInfo,
    MjSensorDataInfo, MjSiteDataInfo, MjTendonDataInfo,
    MjActuatorDataView<'d>, MjActuatorDataViewMut<'d>, MjBodyDataView<'d>, MjBodyDataViewMut<'d>,
    MjCameraDataView<'d>, MjCameraDataViewMut<'d>, MjGeomDataView<'d>, MjGeomDataViewMut<'d>,
    MjJointDataView<'d>, MjJointDataViewMut<'d>, MjLightDataView<'d>, MjLightDataViewMut<'d>,
    MjSensorDataView<'d>, MjSensorDataViewMut<'d>, MjSiteDataView<'d>, MjSiteDataViewMut<'d>,
    MjTendonDataView<'d>, MjTendonDataViewMut<'d>, MjtState,
]);

deprecated_aliases!(mj_batch, "import it from `mujoco_rs::wrappers::mj_batch` instead", [
    MjBatch, MjBatchConfig, MjBatchRecordBuilder<'b>,
]);

deprecated_aliases!(mj_editing, "import it from `mujoco_rs::wrappers::mj_editing` instead", [
    MjSpec,
]);

deprecated_aliases!(mj_option, "import it from `mujoco_rs::wrappers::mj_option` instead", [
    MjOption,
]);

deprecated_aliases!(mj_cache, "import it from `mujoco_rs::wrappers::mj_cache` instead", [
    MjCache,
]);

deprecated_aliases!(mj_logging, "import it from `mujoco_rs::wrappers::mj_logging` instead", [
    MjtLogLevel, MjtLogTopic, MjLogConfig, MjLogMessage,
]);

/// Deprecated path of [`MjData`](mj_data::MjData).
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::wrappers::mj_data` instead")]
pub type MjData<M> = mj_data::MjData<M>;

/// Deprecated path of [`load_plugin_library`](mj_plugin::load_plugin_library).
///
/// # Errors
/// Returns the errors of [`load_plugin_library`](mj_plugin::load_plugin_library).
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::wrappers::mj_plugin` instead")]
pub fn load_plugin_library<P: AsRef<Path>>(path: P) -> Result<(), MjPluginError> {
    mj_plugin::load_plugin_library(path)
}

/// Deprecated path of [`load_all_plugin_libraries`](mj_plugin::load_all_plugin_libraries).
///
/// # Errors
/// Returns the errors of [`load_all_plugin_libraries`](mj_plugin::load_all_plugin_libraries).
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::wrappers::mj_plugin` instead")]
pub fn load_all_plugin_libraries<P: AsRef<Path>>(
    directory: P,
    callback: mj_plugin::MjPluginLibraryLoadCallback,
) -> Result<(), MjPluginError> {
    mj_plugin::load_all_plugin_libraries(directory, callback)
}

/// Deprecated path of [`log_config`](mj_logging::log_config).
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::wrappers::mj_logging` instead")]
pub fn log_config() -> mj_logging::MjLogConfig {
    mj_logging::log_config()
}

/// Deprecated path of [`set_log_config`](mj_logging::set_log_config).
///
/// # Safety
/// The caller upholds the contract of [`set_log_config`](mj_logging::set_log_config).
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::wrappers::mj_logging` instead")]
pub unsafe fn set_log_config(config: mj_logging::MjLogConfig) {
    // SAFETY: the caller upholds the same contract.
    unsafe { mj_logging::set_log_config(config) }
}

/// Deprecated path of [`log_message`](mj_logging::log_message).
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::wrappers::mj_logging` instead")]
pub fn log_message(msg: &mj_logging::MjLogMessage) {
    mj_logging::log_message(msg)
}

/// Deprecated path of [`log_info`](mj_logging::log_info).
///
/// # Panics
/// Panics if `msg` contains interior `\0` characters.
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::wrappers::mj_logging` instead")]
pub fn log_info(topic: mj_logging::MjtLogTopic, msg: &str) {
    mj_logging::log_info(topic, msg)
}

/// Deprecated path of [`log_error`](mj_logging::log_error).
///
/// # Panics
/// Panics under the same conditions as [`log_error`](mj_logging::log_error).
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::wrappers::mj_logging` instead")]
pub fn log_error(msg: &str) -> ! {
    mj_logging::log_error(msg)
}

/// Deprecated path of [`log_warning`](mj_logging::log_warning).
///
/// # Panics
/// Panics if `msg` contains interior `\0` characters.
#[deprecated(since = "8.0.0", note = "import it from `mujoco_rs::wrappers::mj_logging` instead")]
pub fn log_warning(msg: &str) {
    mj_logging::log_warning(msg)
}
