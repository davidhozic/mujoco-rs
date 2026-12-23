//! MjData related.
use crate::{view_creator, info_method, info_with_view, array_slice_dyn};
use crate::wrappers::mj_auxiliary::{MjVisual, MjStatistic};
use crate::wrappers::mj_option::MjOption;
use crate::{getter_setter, mujoco_c::*};
use crate::util::checked_c_len;
use crate::error::MjDataError;

use super::mj_statistic::{MjWarningStat, MjTimerStat, MjSolverStat};
use super::mj_model::{MjModel, MjModelLayout, MjtSameFrame, MjtObjBase, MjtStage};
use super::mj_model::traits::{ModelTypeMut, ModelType};
use super::fun::utility::mju_norm_3;
use super::mj_auxiliary::MjContact;
use super::mj_primitive::*;

use std::ptr::{self, NonNull};
use std::sync::Arc;
use std::ffi::CString;
use std::borrow::Cow;
use std::path::Path;
use std::fmt::Debug;
use std::fs::File;

/*******************************************/
// Types
/// State component elements as integer bitflags and several convenient combinations of these flags. Used by
/// `mj_getState`, `mj_setState` and `mj_stateSize`.
pub type MjtState = mjtState;

/// Constraint types. These values are not used in mjModel, but are used in the mjData field `d->efc_type` when the list
/// of active constraints is constructed at each simulation time step.
pub type MjtConstraint = mjtConstraint;

/// These values are used by the solver internally to keep track of the constraint states.
pub type MjtConstraintState = mjtConstraintState;

/// Warning types. The number of warning types is given by `mjNWARNING` which is also the length of the array
/// `mjData.warning`.
pub type MjtWarning = mjtWarning;

/// Timer types. The number of timer types is given by `mjNTIMER` which is also the length of the array
/// `mjData.timer`, as well as the length of the string array `mjTIMERSTRING` with timer names.
pub type MjtTimer = mjtTimer;

/// Sleep state of an object.
pub type MjtSleepState = mjtSleepState;
/*******************************************/


/**************************************************************************************************/
// MjData
/**************************************************************************************************/

/// Wrapper around the `mjData` struct.
/// Provides lifetime guarantees as well as automatic cleanup.
#[derive(Debug)]
pub struct MjData<M: ModelType> {
    data: NonNull<mjData>,
    model: M
}

// Allow usage in threaded contexts as long as M itself is Send / Sync
// (e.g. Arc<MjModel>). Non-Send M types such as Rc<MjModel> are correctly
// excluded by the M: Send / M: Sync bounds.
// SAFETY: MjData owns its mjData heap allocation exclusively. Send/Sync follow from M's bounds.
unsafe impl<M: ModelType + Send> Send for MjData<M> {}
unsafe impl<M: ModelType + Sync> Sync for MjData<M> {}


impl<M: ModelType> MjData<M> {
    /// Creates a new [`MjData`] linked to `model`.
    ///
    /// # Note
    /// When the model has history buffers (`nhistory > 0`), its `timestep` must be positive;
    /// otherwise MuJoCo reports an error and stops the process.
    ///
    /// # Panics
    /// Panics if MuJoCo fails to allocate the data structure.
    /// Use [`MjData::try_new`] for a fallible alternative.
    pub fn new(model: M) -> Self {
        Self::try_new(model).expect("allocation of MjData failed")
    }

    /// Fallible version of [`MjData::new`].
    ///
    /// # Errors
    /// Returns [`MjDataError::AllocationFailed`] if MuJoCo returns a null pointer from `mj_makeData`.
    ///
    /// Prefer this method over [`MjData::new`] when you want to handle
    /// allocation failures without a panic.
    pub fn try_new(model: M) -> Result<Self, MjDataError> {
        // SAFETY: model.ffi() is a valid non-null mjModel pointer; mj_makeData may return null
        // on allocation failure, handled below.
        let data_ptr = unsafe { mj_makeData(model.ffi()) };
        NonNull::new(data_ptr)
            .map(|data| Self { data, model })
            .ok_or(MjDataError::AllocationFailed)
    }

    /// Sets a new [`MjModel`] to be used within the instance. This can be used to modify [`MjModel`]'s
    /// parameters without causing size mismatches or violating borrow checker's requirements.
    /// This can be done by keeping a clone of the model, which is then modified and swapped.
    /// 
    /// # Panics
    /// Panics if `model` is not compatible with the model this data belongs to
    /// (see [`MjModel::is_compatible_with_model`]).
    /// 
    /// Use [`MjData::try_swap_model`] for a fallible alternative.
    /// 
    /// # Notes
    /// This method only validates the model memory layout.
    /// **Not all model parameters are safe (for correct simulation) to change at runtime.**
    /// See [here](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#mjmodel-changes)
    /// to see what parameters can be changed.
    /// 
    /// If `M` implements [`ModelTypeMut`], prefer
    /// [`model_mut`](MjData::model_mut) for direct in-place modification instead.
    /// 
    /// If model recompilation speed is not an issue,
    /// it is recommended to use [`MjSpec`](crate::wrappers::mj_editing::MjSpec) instead.
    /// 
    /// # Example
    /// ```
    /// # use mujoco_rs::prelude::*;
    /// let mut model_template = Box::new(MjSpec::new().compile().unwrap());
    /// let model_used = model_template.clone();
    /// let mut data = MjData::new(model_used);
    /// 
    /// model_template.opt_mut().timestep = 0.004;
    /// model_template = data.swap_model(model_template);
    /// ```
    pub fn swap_model(&mut self, model: M) -> M {
        self.try_swap_model(model).expect("swap_model failed: the model is not compatible")
    }

    /// Fallible version of [`MjData::swap_model`].
    ///
    /// # Errors
    /// Returns [`MjDataError::IncompatibleModel`] if `model` is not compatible with the model
    /// this data belongs to (see [`MjModel::is_compatible_with_model`]).
    pub fn try_swap_model(&mut self, model: M) -> Result<M, MjDataError> {
        if !self.model.is_compatible_with_model(&model) {
            return Err(MjDataError::IncompatibleModel {
                source: Arc::clone(model.layout()),
                destination: Arc::clone(self.model.layout()),
            });
        }

        // SAFETY: the two models have an equal layout.
        Ok(unsafe { self.swap_model_unchecked(model) })
    }

    /// Unchecked version of [`MjData::swap_model`].
    /// 
    /// This exists because [`MjModelLayout`] is overly strict in order to ease the crate's maintenance.
    ///
    /// # Safety
    /// The `model` must be compatible such that the expected memory
    /// structure is preserved for the needed use. Each plugin instance must also keep its plugin
    /// (an equal `plugin` table), because this data holds the state that plugin created.
    pub unsafe fn swap_model_unchecked(&mut self, model: M) -> M {
        std::mem::replace(&mut self.model, model)
    }

    info_method! { Data, [model], body, [
        xfrc_applied: 6, xpos: 3, xquat: 4, xmat: 9, xipos: 3, xiquat: 4, ximat: 9, subtree_com: 3, cinert: 10,
        crb: 10, cvel: 6, subtree_linvel: 3, subtree_angmom: 3, cacc: 6, cfrc_int: 6, cfrc_ext: 6,
        awake: 1
    ], [], []}
    info_method! { Data, [model], camera, [xpos: 3, xmat: 9], [], []}
    info_method! { Data, [model], geom, [xpos: 3, xquat: 4, xmat: 9], [], []}
    info_method! { Data, [model], site, [xpos: 3, xquat: 4, xmat: 9], [], []}
    info_method! { Data, [model], light, [xpos: 3, xdir: 3], [], []}

    info_method! { Data, [model], actuator,
        [],
        [],
        [ctrl: nu, length: nout, velocity: nout, force: nout, act: na]
    }

    /// Obtains a [`MjJointDataInfo`] struct containing information about the name, id, and
    /// indices required for obtaining a slice view to the correct locations in [`MjData`].
    /// The actual view can be obtained via [`MjJointDataInfo::view`].
    /// # Panics
    /// When the `name` contains '\0' characters, a panic occurs.
    pub fn joint(&self, name: &str) -> Option<MjJointDataInfo> {
        let model = self.model();
        let id = model.name_to_id(MjtObjBase::mjOBJ_JOINT, name)?;
        let nq_range = {
            let slice = model.jnt_qposadr();
            crate::util::optional_sparse_addr_range(slice, id, model.nq() as usize).unwrap_or((0, 0))
        };
        let nv_range = {
            let slice = model.jnt_dofadr();
            crate::util::optional_sparse_addr_range(slice, id, model.nv() as usize).unwrap_or((0, 0))
        };

        let qpos = nq_range;
        let qvel = nv_range;
        let qacc_warmstart = nv_range;
        let qfrc_applied = nv_range;
        let qacc = nv_range;
        let xanchor = (id * 3, 3);
        let xaxis = (id * 3, 3);
        #[allow(non_snake_case)]
        let qLDiagInv = nv_range;
        let qfrc_bias = nv_range;
        let qfrc_passive = nv_range;
        let qfrc_actuator = nv_range;
        let qfrc_smooth = nv_range;
        let qacc_smooth = nv_range;
        let qfrc_constraint = nv_range;
        let qfrc_inverse = nv_range;

        let qfrc_spring = nv_range;
        let qfrc_damper = nv_range;
        let qfrc_gravcomp = nv_range;
        let qfrc_fluid = nv_range;
        let qfrc_adhesion = nv_range;
        let plastic = usize::try_from(model.jnt_plasticadr()[id]).map_or((0, 0), |start| (start, nq_range.1));

        let model_layout = self.model.layout().clone();
        Some(MjJointDataInfo {name: name.to_string(), id, model_layout,
            qpos, qvel, qacc_warmstart, qfrc_applied, qacc, xanchor, xaxis, qLDiagInv, qfrc_bias,
            qfrc_spring, qfrc_damper, qfrc_gravcomp, qfrc_fluid, qfrc_adhesion, qfrc_passive,
            qfrc_actuator, qfrc_smooth, qacc_smooth, qfrc_constraint, qfrc_inverse, plastic
        })
    }

    info_method! { Data, [model], sensor, [], [], [data: nsensordata] }


    info_method! { Data, [model], tendon,
        [wrapadr: 1, wrapnum: 1, efcadr: 1, length: 1, velocity: 1, tref: 1],
        [],
        [J: nJten, Jslip: nJtenslip, cap_beta: ncap, cap_weight: ncap, plastic: nplastic]
    }

    /// Steps the MuJoCo simulation.
    pub fn step(&mut self) {
        unsafe {
            mj_step(self.model.ffi(), self.ffi_mut());
        }
    }

    /// Runs the first phase of a simulation step: computes kinematics and sensor data,
    /// before the user sets controls. Wraps [`mj_step1`].
    pub fn step1(&mut self) {
        unsafe {
            mj_step1(self.model.ffi(), self.ffi_mut());
        }
    }

    /// Runs the second phase of a simulation step: computes dynamics and integrates forward
    /// in time, after the user sets controls. Wraps [`mj_step2`].
    pub fn step2(&mut self) {
        unsafe {
            mj_step2(self.model.ffi(), self.ffi_mut());
        }
    }

    /// Forward dynamics: same as [`mj_step`] but do not integrate in time. Wraps [`mj_forward`].
    pub fn forward(&mut self) {
        unsafe {
            mj_forward(self.model.ffi(), self.ffi_mut());
        }
    }

    /// [`MjData::forward`] dynamics with skip. Wraps [`mj_forwardSkip`].
    pub fn forward_skip(&mut self, skipstage: MjtStage, skipsensor: bool) {
        unsafe {
            mj_forwardSkip(self.model.ffi(), self.ffi_mut(), skipstage as i32, skipsensor as i32);
        }
    }

    /// Inverse dynamics: qacc must be set before calling this function. Wraps [`mj_inverse`].
    pub fn inverse(&mut self) {
        unsafe {
            mj_inverse(self.model.ffi(), self.ffi_mut());
        }
    }

    /// [`MjData::inverse`] dynamics with skip; skipstage is [`MjtStage`]. Wraps [`mj_inverseSkip`].
    pub fn inverse_skip(&mut self, skipstage: MjtStage, skipsensor: bool) {
        unsafe {
            mj_inverseSkip(self.model.ffi(), self.ffi_mut(), skipstage as i32, skipsensor as i32);
        }
    }

    /// Extracts the contact force in the contact frame for the given `contact_id`.
    /// The `contact_id` matches the index of the contact when iterating
    /// via [`MjData::contact`]. Wraps [`mj_contactForce`].
    ///
    /// # Note
    /// This function will return valid results only after running the constraint solver.
    /// The solver runs in [`MjData::step`], [`MjData::step2`] (requires a call to [`MjData::step1`]
    /// first) and [`MjData::forward`].
    /// 
    /// Calling it after the constraint array (`efc_force`) is allocated but not initialized
    /// (e.g., after calling [`MjData::step1`]) will result in garbage values.
    ///
    /// # Panics
    /// Panics when `contact_id` is outside the range of valid contact IDs.
    /// For a fallible version, consider [`MjData::try_contact_force`].
    pub fn contact_force(&self, contact_id: usize) -> [MjtNum; 6] {
        self.try_contact_force(contact_id).unwrap()
    }

    /// Fallible version of [`MjData::contact_force`].
    /// 
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `contact_id` is not in the
    /// range of valid contact IDs.
    pub fn try_contact_force(&self, contact_id: usize) -> Result<[MjtNum; 6], MjDataError> {
        // OVERFLOW SAFETY: ncon cannot be negative unless set through unsafe intentionally.
        let n_contacts = self.ncon() as usize;
        if contact_id >= n_contacts {
            return Err(MjDataError::IndexOutOfBounds { kind: "contact", id: contact_id, upper: n_contacts });
        }

        let mut force = [0.0; 6];
        // SAFETY: all pointers point to pointers of enforced lifetimes, index is checked. 
        unsafe {
            mj_contactForce(
                self.model.ffi(), self.data.as_ptr(),
                contact_id as i32, &mut force
            );
        }
        Ok(force)
    }

    /// Returns `true` when `point` is inside the site `site_id` (the convex hull for a mesh site).
    /// Wraps [`mj_insideSite`].
    ///
    /// # Panics
    /// Panics when `site_id >= nsite`.
    /// For a fallible version, consider [`MjData::try_is_point_inside_site`].
    pub fn is_point_inside_site(&self, site_id: usize, point: &[MjtNum; 3]) -> bool {
        self.try_is_point_inside_site(site_id, point).unwrap()
    }

    /// Fallible version of [`MjData::is_point_inside_site`].
    ///
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `site_id >= nsite`.
    pub fn try_is_point_inside_site(&self, site_id: usize, point: &[MjtNum; 3]) -> Result<bool, MjDataError> {
        let nsite = self.model.ffi().nsite as usize;
        if site_id >= nsite {
            return Err(MjDataError::IndexOutOfBounds { kind: "site_id", id: site_id, upper: nsite });
        }

        // SAFETY: mj_insideSite does not check `site_id`; the check above keeps it below `nsite`.
        Ok(unsafe { mj_insideSite(self.model.ffi(), self.ffi(), site_id as i32, point) } != 0)
    }

    /* Partially auto-generated */

    /// Reset data to defaults.
    ///
    /// # Note
    /// When the model has history buffers (`nhistory > 0`), its `timestep` must be positive;
    /// otherwise MuJoCo reports an error and stops the process.
    pub fn reset(&mut self) {
        unsafe { mj_resetData(self.model.ffi(), self.ffi_mut()) }
    }

    /// Reset data to defaults, fill everything else with debug_value.
    ///
    /// # Note
    /// When the model has history buffers (`nhistory > 0`), its `timestep` must be positive;
    /// otherwise MuJoCo reports an error and stops the process.
    ///
    /// # Safety
    /// `debug_value` is written as raw bytes into every buffer-resident array,
    /// including ones whose element types have validity invariants (e.g.
    /// [`bvh_active`](Self::bvh_active) -> `&[bool]`,
    /// [`body_awake`](Self::body_awake) -> `&[MjtSleepState]`). The caller must
    /// not call such accessors before a subsequent [`reset`](Self::reset) unless
    /// `debug_value` produces valid bit patterns for them.
    pub unsafe fn reset_debug(&mut self, debug_value: u8) {
        unsafe { mj_resetDataDebug(self.model.ffi(), self.ffi_mut(), debug_value) }
    }

    /// Reset data to keyframe `key` (zero-based index).
    ///
    /// # Note
    /// When the model has history buffers (`nhistory > 0`), its `timestep` must be positive;
    /// otherwise MuJoCo reports an error and stops the process.
    ///
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] if `key >= nkey`.
    pub fn reset_keyframe(&mut self, key: usize) -> Result<(), MjDataError> {
        let nkey = self.model.ffi().nkey as usize;
        if key >= nkey {
            return Err(MjDataError::IndexOutOfBounds {
                kind: "key",
                id: key,
                upper: nkey,
            });
        }
        unsafe { mj_resetDataKeyframe(self.model.ffi(), self.ffi_mut(), key as i32) }
        Ok(())
    }

    /// Print mjData to text file, specifying format.
    /// float_format must be a valid printf-style format string for a single float value.
    /// # Returns
    /// `Ok(())` on success.
    /// # Errors
    /// - [`MjDataError::InvalidUtf8Path`] if the path contains invalid UTF-8.
    /// - [`MjDataError::IoError`] if the file cannot be opened for writing.
    /// # Panics
    /// When either string contains '\0' characters, a panic occurs.
    pub fn print_formatted<T: AsRef<Path>>(&self, filename: T, float_format: &str) -> Result<(), MjDataError> {
        let path = filename.as_ref();
        let path_str = path.to_str()
            .ok_or(MjDataError::InvalidUtf8Path)?;
        let c_filename = CString::new(path_str).unwrap();
        let c_float_format = CString::new(float_format).unwrap();
        // MuJoCo only logs a warning when it cannot open the file, so open it here first.
        File::create(path)
            .map_err(|e| MjDataError::IoError { path: path.to_path_buf(), kind: e.kind() })?;
        unsafe { mj_printFormattedData(self.model.ffi(), self.ffi(), c_filename.as_ptr(), c_float_format.as_ptr()) }
        Ok(())
    }

    /// Print data to text file.
    /// # Returns
    /// `Ok(())` on success.
    /// # Errors
    /// - [`MjDataError::InvalidUtf8Path`] if the path contains invalid UTF-8.
    /// - [`MjDataError::IoError`] if the file cannot be opened for writing.
    /// # Panics
    /// When the filename contains '\0' characters, a panic occurs.
    pub fn print<T: AsRef<Path>>(&self, filename: T) -> Result<(), MjDataError> {
        let path = filename.as_ref();
        let path_str = path.to_str()
            .ok_or(MjDataError::InvalidUtf8Path)?;
        let c_filename = CString::new(path_str).unwrap();
        // MuJoCo only logs a warning when it cannot open the file, so open it here first.
        File::create(path)
            .map_err(|e| MjDataError::IoError { path: path.to_path_buf(), kind: e.kind() })?;
        unsafe { mj_printData(self.model.ffi(), self.ffi(), c_filename.as_ptr()) }
        Ok(())
    }

    /// Run position-dependent computations.
    pub fn fwd_position(&mut self) {
        unsafe { mj_fwdPosition(self.model.ffi(), self.ffi_mut()) }
    }

    /// Run velocity-dependent computations.
    pub fn fwd_velocity(&mut self) {
        unsafe { mj_fwdVelocity(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute actuator force qfrc_actuator.
    pub fn fwd_actuation(&mut self) {
        unsafe { mj_fwdActuation(self.model.ffi(), self.ffi_mut()) }
    }

    /// Add up all non-constraint forces, compute qacc_smooth.
    pub fn fwd_acceleration(&mut self) {
        unsafe { mj_fwdAcceleration(self.model.ffi(), self.ffi_mut()) }
    }

    /// Run selected constraint solver.
    pub fn fwd_constraint(&mut self) {
        unsafe { mj_fwdConstraint(self.model.ffi(), self.ffi_mut()) }
    }

    /// Euler integrator, semi-implicit in velocity.
    pub fn euler(&mut self) {
        unsafe { mj_Euler(self.model.ffi(), self.ffi_mut()) }
    }

    /// Runge-Kutta explicit order-N integrator.
    ///
    /// # Panics
    /// Panics if `n != 4`. The underlying MuJoCo C implementation only supports N=4;
    /// any other value causes an unconditional process abort via `mjERROR`.
    pub fn runge_kutta(&mut self, n: u32) {
        assert!(n == 4, "mj_RungeKutta only supports N=4, got {n}");
        unsafe { mj_RungeKutta(self.model.ffi(), self.ffi_mut(), n as i32) }
    }

    /// Implicit-in-velocity integrators.
    pub fn implicit(&mut self) {
        unsafe { mj_implicit(self.model.ffi(), self.ffi_mut()) }
    }

    /// Run position-dependent computations in inverse dynamics.
    pub fn inv_position(&mut self) {
        unsafe { mj_invPosition(self.model.ffi(), self.ffi_mut()) }
    }

    /// Run velocity-dependent computations in inverse dynamics.
    pub fn inv_velocity(&mut self) {
        unsafe { mj_invVelocity(self.model.ffi(), self.ffi_mut()) }
    }

    /// Apply the analytical formula for inverse constraint dynamics.
    pub fn inv_constraint(&mut self) {
        unsafe { mj_invConstraint(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compare forward and inverse dynamics, save results in `solver_fwdinv`.
    pub fn compare_fwd_inv(&mut self) {
        unsafe { mj_compareFwdInv(self.model.ffi(), self.ffi_mut()) }
    }

    /// Evaluate position-dependent sensors.
    pub fn sensor_pos(&mut self) {
        unsafe { mj_sensorPos(self.model.ffi(), self.ffi_mut()) }
    }

    /// Evaluate velocity-dependent sensors.
    pub fn sensor_vel(&mut self) {
        unsafe { mj_sensorVel(self.model.ffi(), self.ffi_mut()) }
    }

    /// Evaluate acceleration and force-dependent sensors.
    pub fn sensor_acc(&mut self) {
        unsafe { mj_sensorAcc(self.model.ffi(), self.ffi_mut()) }
    }

    /// Evaluate position-dependent energy (potential).
    pub fn energy_pos(&mut self) {
        unsafe { mj_energyPos(self.model.ffi(), self.ffi_mut()) }
    }

    /// Evaluate velocity-dependent energy (kinetic).
    pub fn energy_vel(&mut self) {
        unsafe { mj_energyVel(self.model.ffi(), self.ffi_mut()) }
    }

    /// Check qpos, reset if any element is too big or nan.
    pub fn check_pos(&mut self) {
        unsafe { mj_checkPos(self.model.ffi(), self.ffi_mut()) }
    }

    /// Check qvel, reset if any element is too big or nan.
    pub fn check_vel(&mut self) {
        unsafe { mj_checkVel(self.model.ffi(), self.ffi_mut()) }
    }

    /// Check qacc, reset if any element is too big or nan.
    pub fn check_acc(&mut self) {
        unsafe { mj_checkAcc(self.model.ffi(), self.ffi_mut()) }
    }

    /// Run forward kinematics.
    pub fn kinematics(&mut self) {
        unsafe { mj_kinematics(self.model.ffi(), self.ffi_mut()) }
    }

    /// Map inertias and motion dofs to global frame centered at CoM.
    pub fn com_pos(&mut self) {
        unsafe { mj_comPos(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute camera and light positions and orientations.
    pub fn camlight(&mut self) {
        unsafe { mj_camlight(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute flex-related quantities.
    pub fn flex_comp(&mut self) {
        unsafe { mj_flex(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute tendon lengths and moment arms.
    pub fn tendon_comp(&mut self) {
        unsafe { mj_tendon(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute actuator transmission lengths and moments.
    pub fn transmission(&mut self) {
        unsafe { mj_transmission(self.model.ffi(), self.ffi_mut()) }
    }

    /// Run composite rigid body inertia algorithm (CRB).
    pub fn crb_comp(&mut self) {
        unsafe { mj_crb(self.model.ffi(), self.ffi_mut()) }
    }

    /// Make inertia matrix.
    pub fn make_m(&mut self) {
        unsafe { mj_makeM(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute sparse L'*D*L factorization of inertia matrix.
    pub fn factor_m(&mut self) {
        unsafe { mj_factorM(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute cvel, cdof_dot.
    pub fn com_vel(&mut self) {
        unsafe { mj_comVel(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute qfrc_passive from spring-dampers, gravity compensation and fluid forces.
    pub fn passive(&mut self) {
        unsafe { mj_passive(self.model.ffi(), self.ffi_mut()) }
    }

    /// Sub-tree linear velocity and angular momentum: compute subtree_linvel, subtree_angmom.
    pub fn subtree_vel(&mut self) {
        unsafe { mj_subtreeVel(self.model.ffi(), self.ffi_mut()) }
    }

    /// RNE: compute M(qpos)*qacc + C(qpos,qvel); flg_acc=false removes inertial term.
    /// Returns a newly allocated vector of `nv` elements. Wraps [`mj_rne`].
    pub fn rne(&mut self, flg_acc: bool) -> Vec<MjtNum> {
        let mut out = vec![0.0; self.model.ffi().nv as usize];
        self.rne_into(flg_acc, &mut out);
        out
    }

    /// Same as [`MjData::rne`], except it writes the `nv` elements into `result`.
    /// Elements of `result` above index `nv` keep their previous values.
    ///
    /// # Panics
    /// Panics if `result` holds fewer than `nv` elements.
    /// Use [`MjData::try_rne_into`] for a fallible alternative.
    pub fn rne_into(&mut self, flg_acc: bool, result: &mut [MjtNum]) {
        self.try_rne_into(flg_acc, result).unwrap()
    }

    /// Fallible version of [`MjData::rne_into`].
    ///
    /// # Errors
    /// Returns [`MjDataError::BufferTooSmall`] if `result.len() < nv`.
    pub fn try_rne_into(&mut self, flg_acc: bool, result: &mut [MjtNum]) -> Result<(), MjDataError> {
        let nv = self.model.ffi().nv as usize;
        if result.len() < nv {
            return Err(MjDataError::BufferTooSmall { name: "result", got: result.len(), needed: nv });
        }
        // SAFETY: the guard above proves result holds at least the nv elements that mj_rne writes.
        unsafe { mj_rne(self.model.ffi(), self.ffi_mut(), flg_acc as i32, result.as_mut_ptr()) };
        Ok(())
    }

    /// RNE with complete data: compute cacc, cfrc_ext, cfrc_int.
    /// Wraps [`mj_rnePostConstraint`].
    pub fn rne_post_constraint(&mut self) {
        unsafe { mj_rnePostConstraint(self.model.ffi(), self.ffi_mut()) }
    }

    /// Run collision detection.
    pub fn collision(&mut self) {
        unsafe { mj_collision(self.model.ffi(), self.ffi_mut()) }
    }

    /// Construct constraints.
    pub fn make_constraint(&mut self) {
        unsafe { mj_makeConstraint(self.model.ffi(), self.ffi_mut()) }
    }

    /// Find constraint islands.
    pub fn island(&mut self) {
        unsafe { mj_island(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute efc_Y (dual or diagexact), efc_diagA (diagexact), and inverse constraint inertia efc_AR (dual).
    pub fn project_constraint(&mut self) {
        unsafe { mj_projectConstraint(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute efc_vel, efc_aref.
    pub fn reference_constraint(&mut self) {
        unsafe { mj_referenceConstraint(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute efc_state, efc_force, qfrc_constraint.
    /// If cost is not `None`, set `*cost = s(jar)` where `jar = efc_J*qacc - efc_aref`.
    /// # Errors
    /// Returns [`MjDataError::BufferTooSmall`] if `jar.len() < nefc` (buffer too small).
    pub fn constraint_update(&mut self, jar: &[MjtNum], cost: Option<&mut MjtNum>) -> Result<(), MjDataError> {
        let nefc = self.ffi().nefc as usize;
        if jar.len() < nefc {
            return Err(MjDataError::BufferTooSmall { name: "jar", got: jar.len(), needed: nefc });
        }

        unsafe { mj_constraintUpdate(
            self.model.ffi(), self.ffi_mut(),
            jar.as_ptr(), cost.map_or(ptr::null_mut(), |x| x as *mut MjtNum)
        ) };

        Ok(())
    }

    /// Initializes the actuator history buffer for actuator `id`. Wraps [`mj_initCtrlHistory`].
    /// `times`: optional timestamps slice of length `nsample`; `None` keeps existing timestamps.
    /// `values`: control values slice of length `nsample * ctrlnum`.
    /// # Note
    /// The timestamps must be strictly increasing; otherwise MuJoCo reports an error and stops
    /// the process.
    /// # Errors
    /// - [`MjDataError::IndexOutOfBounds`] if `id >= nactuator`.
    /// - [`MjDataError::NoHistoryBuffer`] if the actuator has no history buffer.
    /// - [`MjDataError::LengthMismatch`] if `times` or `values` have the wrong length.
    pub fn init_ctrl_history(&mut self, id: usize, times: Option<&[MjtNum]>, values: &[MjtNum]) -> Result<(), MjDataError> {
        let nactuator = self.model.ffi().nactuator as usize;
        if id >= nactuator {
            return Err(MjDataError::IndexOutOfBounds { kind: "actuator_id", id, upper: nactuator });
        }

        let nsample = self.model.actuator_history()[id][0];
        if nsample <= 0 {
            return Err(MjDataError::NoHistoryBuffer { kind: "actuator", id });
        }

        let nsample = nsample as usize;
        let ctrl_val_required = nsample * self.model.actuator_ctrlnum()[id] as usize;
        if let Some(t) = times
            && t.len() != nsample
        {
            return Err(MjDataError::LengthMismatch { name: "times", expected: nsample, got: t.len() });
        }
        if values.len() != ctrl_val_required {
            return Err(MjDataError::LengthMismatch { name: "values", expected: ctrl_val_required, got: values.len() });
        }

        unsafe {
            mj_initCtrlHistory(
                self.model.ffi(), self.ffi_mut(), id as i32,
                times.map_or(ptr::null(), |x| x.as_ptr()),
                values.as_ptr()
            );
        }

        Ok(())
    }

    /// Initializes the sensor history buffer for sensor `id`. Wraps [`mj_initSensorHistory`].
    /// `times`: optional timestamps slice of length `nsample`; `None` keeps existing timestamps.
    /// `values`: sensor values slice of length `nsample * dim`.
    /// `phase`: time phase offset.
    /// # Note
    /// The timestamps must be strictly increasing; otherwise MuJoCo reports an error and stops
    /// the process.
    /// # Errors
    /// - [`MjDataError::IndexOutOfBounds`] if `id >= nsensor`.
    /// - [`MjDataError::NoHistoryBuffer`] if the sensor has no history buffer.
    /// - [`MjDataError::LengthMismatch`] if `times` or `values` have the wrong length.
    pub fn init_sensor_history(&mut self, id: usize, times: Option<&[MjtNum]>, values: &[MjtNum], phase: MjtNum) -> Result<(), MjDataError> {
        let nsensor = self.model.ffi().nsensor as usize;
        if id >= nsensor {
            return Err(MjDataError::IndexOutOfBounds { kind: "sensor_id", id, upper: nsensor });
        }

        let nsample = self.model.sensor_history()[id][0];
        if nsample <= 0 {
            return Err(MjDataError::NoHistoryBuffer { kind: "sensor", id });
        }

        let dim = self.model.sensor_dim()[id] as usize;
        let required = (nsample as usize) * dim;

        if let Some(t) = times
            && t.len() != nsample as usize
        {
            return Err(MjDataError::LengthMismatch { name: "times", expected: nsample as usize, got: t.len() });
        }
        if values.len() != required {
            return Err(MjDataError::LengthMismatch { name: "values", expected: required, got: values.len() });
        }

        unsafe {
            mj_initSensorHistory(
                self.model.ffi(), self.ffi_mut(), id as i32,
                times.map_or(ptr::null(), |x| x.as_ptr()),
                values.as_ptr(), phase
            );
        }

        Ok(())
    }

    /// Same as [`MjData::read_ctrl`], except the value(s) are written into `dst` instead of being returned.
    /// Wraps [`mj_readCtrl`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `id >= nactuator`.
    /// Returns [`MjDataError::LengthMismatch`] when `dst.len() != actuator_ctrlnum[id]`.
    pub fn read_ctrl_into(&self, id: usize, time: MjtNum, interp: i32, dst: &mut [MjtNum]) -> Result<(), MjDataError> {
        let nactuator = self.model.ffi().nactuator as usize;
        if id >= nactuator {
            return Err(MjDataError::IndexOutOfBounds { kind: "actuator_id", id, upper: nactuator });
        }

        let dim = self.model.actuator_ctrlnum()[id] as usize;
        if dst.len() != dim {
            return Err(MjDataError::LengthMismatch { name: "dst", expected: dim, got: dst.len() });
        }
        // SAFETY: id < nactuator was checked and dst holds actuator_ctrlnum[id] elements, which is the
        // length mj_readCtrl writes and the length of the slice behind a returned pointer.
        let ptr = unsafe { mj_readCtrl(self.model.ffi(), self.ffi(), id as i32, time, dst.as_mut_ptr(), interp) };
        if !ptr.is_null() {
            // C returned a pointer (no interpolation) - copy into dst.
            dst.copy_from_slice(unsafe { std::slice::from_raw_parts(ptr, dim) });
        }
        Ok(())
    }

    /// Same as [`MjData::read_ctrl`], except the value(s) are returned as a stack-allocated `[MjtNum; N]`.
    /// Wraps [`mj_readCtrl`].
    /// # Panics
    /// Panics when `id >= nactuator` or `N != actuator_ctrlnum[id]`.
    /// Use [`MjData::try_read_ctrl_fixed`] for a fallible alternative.
    pub fn read_ctrl_fixed<const N: usize>(&self, id: usize, time: MjtNum, interp: i32) -> [MjtNum; N] {
        self.try_read_ctrl_fixed(id, time, interp).unwrap()
    }

    /// Fallible version of [`MjData::read_ctrl_fixed`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `id >= nactuator`.
    /// Returns [`MjDataError::LengthMismatch`] when `N != actuator_ctrlnum[id]`.
    pub fn try_read_ctrl_fixed<const N: usize>(&self, id: usize, time: MjtNum, interp: i32) -> Result<[MjtNum; N], MjDataError> {
        let nactuator = self.model.ffi().nactuator as usize;
        if id >= nactuator {
            return Err(MjDataError::IndexOutOfBounds { kind: "actuator_id", id, upper: nactuator });
        }

        let dim = self.model.actuator_ctrlnum()[id] as usize;
        if N != dim {
            return Err(MjDataError::LengthMismatch { name: "N", expected: dim, got: N });
        }
        let mut out = [0.0 as MjtNum; N];
        // SAFETY: id < nactuator was checked and out holds actuator_ctrlnum[id] elements, which is the
        // length mj_readCtrl writes and the length of the slice behind a returned pointer.
        let ptr = unsafe { mj_readCtrl(self.model.ffi(), self.ffi(), id as i32, time, out.as_mut_ptr(), interp) };
        if !ptr.is_null() {
            out.copy_from_slice(unsafe { std::slice::from_raw_parts(ptr, N) });
        }
        Ok(out)
    }

    /// Read the control value(s) for an actuator at a given time, taking delays into account.
    /// If no history buffer exists, [`Cow::Borrowed`] is returned, containing actuator's slice of [`MjData::ctrl`].
    /// If a history buffer exists (i.e., the actuator's nsample > 0), read from the delay buffer at
    /// `time - `[`MjModel::actuator_delay`]`[id]`.
    /// 
    /// When linear or cubic interpolation is used (`interp`: -1=use the model's `interp` setting, 0=ZOH, 1=linear,
    /// 2=cubic), and is required (`time - delay` lies strictly between two samples in buffer, without matching one),
    /// [`Cow::Owned`] is returned with the interpolated result. Otherwise (exact match, ZOH, or `time - delay` outside
    /// the buffer's time range), [`Cow::Borrowed`] is returned, containing actuator's slice in the delay buffer.
    /// See also [`read_ctrl_fixed`](Self::read_ctrl_fixed), [`read_ctrl_into`](Self::read_ctrl_into).
    /// Wraps [`mj_readCtrl`].
    /// # Panics
    /// Panics when `id >= nactuator`. Use [`MjData::try_read_ctrl`] for a fallible alternative.
    pub fn read_ctrl(&self, id: usize, time: MjtNum, interp: i32) -> Cow<'_, [MjtNum]> {
        self.try_read_ctrl(id, time, interp).unwrap()
    }

    /// Fallible version of [`MjData::read_ctrl`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `id >= nactuator`.
    pub fn try_read_ctrl(&self, id: usize, time: MjtNum, interp: i32) -> Result<Cow<'_, [MjtNum]>, MjDataError> {
        let nactuator = self.model.ffi().nactuator as usize;
        if id >= nactuator {
            return Err(MjDataError::IndexOutOfBounds { kind: "actuator_id", id, upper: nactuator });
        }

        // Interpolation. Mirrors mj_readCtrl.
        let dim = self.model.actuator_ctrlnum()[id] as usize;
        let [nsample, model_interp] = self.model.actuator_history()[id];
        let resolved_interp = if interp < 0 { model_interp } else { interp };
        let mut interpolated_ctrl = (nsample != 0 && resolved_interp != 0).then(|| vec![0.0; dim]);

        // SAFETY: id < nactuator was checked. The buffer is null when C returns a pointer and holds
        // actuator_ctrlnum[id] elements when C interpolates into it.
        let ptr = unsafe { mj_readCtrl(
            self.model.ffi(), self.ffi(),
            id as i32, time,
            interpolated_ctrl.as_mut().map_or(ptr::null_mut(), |x| x.as_mut_ptr()), interp
        ) };

        Ok(
            if ptr.is_null() {
                Cow::Owned(interpolated_ctrl.unwrap())
            }
            else {
                // SAFETY: the pointer is not null (checked above) and the `dim` is read from the model for the specific
                // actuator in question.
                Cow::Borrowed(unsafe { std::slice::from_raw_parts(ptr, dim) })
            }
        )
    }

    /// Same as [`MjData::read_sensor`], except the value(s) are written into `dst` instead of being returned.
    /// Wraps [`mj_readSensor`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `id >= nsensor`.
    /// Returns [`MjDataError::LengthMismatch`] when `dst.len() != sensor_dim[id]`.
    pub fn read_sensor_into(&self, id: usize, time: MjtNum, interp: i32, dst: &mut [MjtNum]) -> Result<(), MjDataError> {
        let nsensor = self.model.ffi().nsensor as usize;
        if id >= nsensor {
            return Err(MjDataError::IndexOutOfBounds { kind: "sensor_id", id, upper: nsensor });
        }

        let dim = self.model.sensor_dim()[id] as usize;
        if dst.len() != dim {
            return Err(MjDataError::LengthMismatch { name: "dst", expected: dim, got: dst.len() });
        }
        let ptr = unsafe { mj_readSensor(self.model.ffi(), self.ffi(), id as i32, time, dst.as_mut_ptr(), interp) };
        if !ptr.is_null() {
            // C returned a pointer (no interpolation) - copy into dst.
            dst.copy_from_slice(unsafe { std::slice::from_raw_parts(ptr, dim) });
        }
        Ok(())
    }

    /// Same as [`MjData::read_sensor`], except the value(s) are returned as a stack-allocated `[MjtNum; N]`.
    /// Wraps [`mj_readSensor`].
    /// # Panics
    /// Panics when `id >= nsensor` or `N != sensor_dim[id]`.
    /// Use [`MjData::try_read_sensor_fixed`] for a fallible alternative.
    pub fn read_sensor_fixed<const N: usize>(&self, id: usize, time: MjtNum, interp: i32) -> [MjtNum; N] {
        self.try_read_sensor_fixed(id, time, interp).unwrap()
    }

    /// Fallible version of [`MjData::read_sensor_fixed`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `id >= nsensor`.
    /// Returns [`MjDataError::LengthMismatch`] when `N != sensor_dim[id]`.
    pub fn try_read_sensor_fixed<const N: usize>(&self, id: usize, time: MjtNum, interp: i32) -> Result<[MjtNum; N], MjDataError> {
        let nsensor = self.model.ffi().nsensor as usize;
        if id >= nsensor {
            return Err(MjDataError::IndexOutOfBounds { kind: "sensor_id", id, upper: nsensor });
        }

        let dim = self.model.sensor_dim()[id] as usize;
        if N != dim {
            return Err(MjDataError::LengthMismatch { name: "N", expected: dim, got: N });
        }
        let mut out = [0.0 as MjtNum; N];
        let ptr = unsafe { mj_readSensor(self.model.ffi(), self.ffi(), id as i32, time, out.as_mut_ptr(), interp) };
        if !ptr.is_null() {
            // C returned a pointer (no interpolation) - copy into out.
            out.copy_from_slice(unsafe { std::slice::from_raw_parts(ptr, N) });
        }
        Ok(out)
    }

    /// Read the sensor value(s) for a sensor at a given time, taking delays into account.
    /// If no history buffer exists, [`Cow::Borrowed`] is returned, containing sensor's slice of [`MjData::sensordata`].
    /// If a history buffer exists (i.e., the sensor's nsample > 0), read from the delay buffer at
    /// `time - `[`MjModel::sensor_delay`]`[id]`.
    /// 
    /// When linear or cubic interpolation is used (`interp`: -1=use the model's `interp` setting, 0=ZOH, 1=linear,
    /// 2=cubic), and is required (`time - delay` lies strictly between two samples in buffer, without matching one),
    /// [`Cow::Owned`] is returned with the interpolated result. Otherwise (exact match, ZOH, or `time - delay` outside
    /// the buffer's time range), [`Cow::Borrowed`] is returned, containing sensor's slice in the delay buffer.
    /// See also [`read_sensor_fixed`](Self::read_sensor_fixed), [`read_sensor_into`](Self::read_sensor_into).
    /// Wraps [`mj_readSensor`].
    /// # Panics
    /// Panics when `id >= nsensor`. Use [`MjData::try_read_sensor`] for a fallible alternative.
    pub fn read_sensor(&self, id: usize, time: MjtNum, interp: i32) -> Cow<'_, [MjtNum]> {
        self.try_read_sensor(id, time, interp).unwrap()
    }

    /// Fallible version of [`MjData::read_sensor`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `id >= nsensor`.
    pub fn try_read_sensor(&self, id: usize, time: MjtNum, interp: i32) -> Result<Cow<'_, [MjtNum]>, MjDataError> {
        let nsensor = self.model.ffi().nsensor as usize;
        if id >= nsensor {
            return Err(MjDataError::IndexOutOfBounds { kind: "sensor_id", id, upper: nsensor });
        }

        let dim = self.model.sensor_dim()[id] as usize;
        let mut out = vec![0.0 as MjtNum; dim];
        let ptr = unsafe { mj_readSensor(self.model.ffi(), self.ffi(), id as i32, time, out.as_mut_ptr(), interp) };
        if !ptr.is_null() {
            // C returned a pointer (no interpolation) - borrow it directly.
            Ok(Cow::Borrowed(unsafe { std::slice::from_raw_parts(ptr, dim) }))
        } else {
            // C wrote result into out.
            Ok(Cow::Owned(out))
        }
    }

    /// Adds a contact to the contact list.
    ///
    /// This wraps `mj_addContact`, an advanced entry point intended for custom collision routines:
    /// it copies `con` into the data arena verbatim, without validating it.
    ///
    /// # Returns
    /// `Ok(())` on success.
    ///
    /// # Errors
    /// Returns [`MjDataError::ContactBufferFull`] if the contact buffer is full.
    ///
    /// # Safety
    /// The caller must ensure `con` is a valid contact for the model in this data. MuJoCo later
    /// indexes several of the stored contact's fields without any bounds check (when building
    /// constraints and when reading contact forces), so a malformed contact can cause out-of-bounds
    /// access.
    pub unsafe fn add_contact(&mut self, con: &MjContact) -> Result<(), MjDataError> {
        match unsafe { mj_addContact(self.model.ffi(), self.ffi_mut(), con) } {
            0 => Ok(()),
            _ => Err(MjDataError::ContactBufferFull),
        }
    }

    /// Compute 3/6-by-nv end-effector Jacobian of a global point attached to the given body.
    /// Set `jacp` to `true` to calculate the translational Jacobian and `jacr` to `true` for
    /// the rotational Jacobian. Returns a `(Vec, Vec)` for translation and rotation. Empty `Vec`s
    /// indicate that the corresponding Jacobian was not computed.
    /// # Panics
    /// Panics when `body_id >= nbody`. Use [`MjData::try_jac`] for a fallible alternative.
    pub fn jac(&self, jacp: bool, jacr: bool, point: &[MjtNum; 3], body_id: usize) -> (Vec<MjtNum>, Vec<MjtNum>) {
        self.try_jac(jacp, jacr, point, body_id).unwrap()
    }

    /// Fallible version of [`MjData::jac`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `body_id` is `>= nbody`.
    pub fn try_jac(&self, jacp: bool, jacr: bool, point: &[MjtNum; 3], body_id: usize) -> Result<(Vec<MjtNum>, Vec<MjtNum>), MjDataError> {
        let nbody = self.model.ffi().nbody;
        if body_id >= nbody as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "body_id", id: body_id, upper: nbody as usize });
        }
        let required_len = 3 * self.model.ffi().nv as usize;
        let mut jacp_vec = if jacp { vec![0 as MjtNum; required_len] } else { vec![] };
        let mut jacr_vec = if jacr { vec![0 as MjtNum; required_len] } else { vec![] };
        unsafe {
            mj_jac(
                self.model.ffi(), self.ffi(),
                if jacp { jacp_vec.as_mut_ptr() } else { ptr::null_mut() },
                if jacr { jacr_vec.as_mut_ptr() } else { ptr::null_mut() },
                point, body_id as i32,
            )
        };
        Ok((jacp_vec, jacr_vec))
    }

    /// Compute body frame end-effector Jacobian.
    /// Set `jacp`/`jacr` to `true` to calculate translational/rotational components.
    /// Returns `(Vec, Vec)` for translation and rotation. Empty `Vec`s indicate not computed.
    /// # Panics
    /// Panics when `body_id` is out of range. Use [`MjData::try_jac_body`] for a fallible alternative.
    pub fn jac_body(&self, jacp: bool, jacr: bool, body_id: usize) -> (Vec<MjtNum>, Vec<MjtNum>) {
        self.try_jac_body(jacp, jacr, body_id).unwrap()
    }

    /// Fallible version of [`MjData::jac_body`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `body_id` is out of range.
    pub fn try_jac_body(&self, jacp: bool, jacr: bool, body_id: usize) -> Result<(Vec<MjtNum>, Vec<MjtNum>), MjDataError> {
        let nbody = self.model.ffi().nbody;
        if body_id >= nbody as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "body_id", id: body_id, upper: nbody as usize });
        }
        let required_len = 3 * self.model.ffi().nv as usize;
        let mut jacp_vec = if jacp { vec![0 as MjtNum; required_len] } else { vec![] };
        let mut jacr_vec = if jacr { vec![0 as MjtNum; required_len] } else { vec![] };
        unsafe {
            mj_jacBody(
                self.model.ffi(), self.ffi(),
                if jacp { jacp_vec.as_mut_ptr() } else { ptr::null_mut() },
                if jacr { jacr_vec.as_mut_ptr() } else { ptr::null_mut() },
                body_id as i32,
            )
        };
        Ok((jacp_vec, jacr_vec))
    }

    /// Compute body center-of-mass end-effector Jacobian.
    /// Set `jacp`/`jacr` to `true` to calculate translational/rotational components.
    /// Returns `(Vec, Vec)` for translation and rotation. Empty `Vec`s indicate not computed.
    /// # Panics
    /// Panics when `body_id` is out of range. Use [`MjData::try_jac_body_com`] for a fallible alternative.
    pub fn jac_body_com(&self, jacp: bool, jacr: bool, body_id: usize) -> (Vec<MjtNum>, Vec<MjtNum>) {
        self.try_jac_body_com(jacp, jacr, body_id).unwrap()
    }

    /// Fallible version of [`MjData::jac_body_com`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `body_id` is out of range.
    pub fn try_jac_body_com(&self, jacp: bool, jacr: bool, body_id: usize) -> Result<(Vec<MjtNum>, Vec<MjtNum>), MjDataError> {
        let nbody = self.model.ffi().nbody;
        if body_id >= nbody as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "body_id", id: body_id, upper: nbody as usize });
        }
        let required_len = 3 * self.model.ffi().nv as usize;
        let mut jacp_vec = if jacp { vec![0 as MjtNum; required_len] } else { vec![] };
        let mut jacr_vec = if jacr { vec![0 as MjtNum; required_len] } else { vec![] };
        unsafe {
            mj_jacBodyCom(
                self.model.ffi(), self.ffi(),
                if jacp { jacp_vec.as_mut_ptr() } else { ptr::null_mut() },
                if jacr { jacr_vec.as_mut_ptr() } else { ptr::null_mut() },
                body_id as i32,
            )
        };
        Ok((jacp_vec, jacr_vec))
    }

    /// Compute subtree center-of-mass end-effector Jacobian (translational only).
    /// Returns a `Vec` of length `3 * nv` (row-major 3xnv matrix).
    /// # Panics
    /// Panics when `body_id` is out of range. Use [`MjData::try_jac_subtree_com`] for a fallible alternative.
    pub fn jac_subtree_com(&mut self, body_id: usize) -> Vec<MjtNum> {
        self.try_jac_subtree_com(body_id).unwrap()
    }

    /// Fallible version of [`MjData::jac_subtree_com`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `body_id` is out of range.
    pub fn try_jac_subtree_com(&mut self, body_id: usize) -> Result<Vec<MjtNum>, MjDataError> {
        let mut jacp_vec = vec![0 as MjtNum; 3 * self.model.ffi().nv as usize];
        self.try_jac_subtree_com_into(body_id, &mut jacp_vec)?;
        Ok(jacp_vec)
    }

    /// Same as [`MjData::jac_subtree_com`], except it writes the `3 * nv` elements into `jacp`.
    /// Elements of `jacp` above index `3 * nv` keep their previous values.
    /// 
    /// # Panics
    /// Panics when `body_id` is out of range, or when `jacp` holds fewer than `3 * nv` elements.
    /// Use [`MjData::try_jac_subtree_com_into`] for a fallible alternative.
    pub fn jac_subtree_com_into(&mut self, body_id: usize, jacp: &mut [MjtNum]) {
        self.try_jac_subtree_com_into(body_id, jacp).unwrap()
    }

    /// Fallible version of [`MjData::jac_subtree_com_into`].
    /// # Errors
    /// - Returns [`MjDataError::IndexOutOfBounds`] when `body_id` is out of range.
    /// - Returns [`MjDataError::BufferTooSmall`] when `jacp.len() < 3 * nv`.
    pub fn try_jac_subtree_com_into(&mut self, body_id: usize, jacp: &mut [MjtNum]) -> Result<(), MjDataError> {
        let nbody = self.model.ffi().nbody;
        if body_id >= nbody as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "body_id", id: body_id, upper: nbody as usize });
        }

        let required_len = 3 * self.model.ffi().nv as usize;
        if jacp.len() < required_len {
            return Err(MjDataError::BufferTooSmall { name: "jacp", got: jacp.len(), needed: required_len });
        }

        // SAFETY: the guards above prove body_id is in range and jacp holds at least the
        // 3 * nv elements that mj_jacSubtreeCom writes.
        unsafe {
            mj_jacSubtreeCom(
                self.model.ffi(), self.ffi_mut(),
                jacp.as_mut_ptr(),
                body_id as i32,
            )
        };
        Ok(())
    }

    /// Compute geom end-effector Jacobian.
    /// Set `jacp`/`jacr` to `true` to calculate translational/rotational components.
    /// Returns `(Vec, Vec)` for translation and rotation. Empty `Vec`s indicate not computed.
    /// # Panics
    /// Panics when `geom_id` is out of range. Use [`MjData::try_jac_geom`] for a fallible alternative.
    pub fn jac_geom(&self, jacp: bool, jacr: bool, geom_id: usize) -> (Vec<MjtNum>, Vec<MjtNum>) {
        self.try_jac_geom(jacp, jacr, geom_id).unwrap()
    }

    /// Fallible version of [`MjData::jac_geom`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `geom_id` is out of range.
    pub fn try_jac_geom(&self, jacp: bool, jacr: bool, geom_id: usize) -> Result<(Vec<MjtNum>, Vec<MjtNum>), MjDataError> {
        let ngeom = self.model.ffi().ngeom;
        if geom_id >= ngeom as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "geom_id", id: geom_id, upper: ngeom as usize });
        }
        let required_len = 3 * self.model.ffi().nv as usize;
        let mut jacp_vec = if jacp { vec![0 as MjtNum; required_len] } else { vec![] };
        let mut jacr_vec = if jacr { vec![0 as MjtNum; required_len] } else { vec![] };
        unsafe {
            mj_jacGeom(
                self.model.ffi(), self.ffi(),
                if jacp { jacp_vec.as_mut_ptr() } else { ptr::null_mut() },
                if jacr { jacr_vec.as_mut_ptr() } else { ptr::null_mut() },
                geom_id as i32,
            )
        };
        Ok((jacp_vec, jacr_vec))
    }

    /// Compute site end-effector Jacobian.
    /// Set `jacp`/`jacr` to `true` to calculate translational/rotational components.
    /// Returns `(Vec, Vec)` for translation and rotation. Empty `Vec`s indicate not computed.
    /// # Panics
    /// Panics when `site_id` is out of range. Use [`MjData::try_jac_site`] for a fallible alternative.
    pub fn jac_site(&self, jacp: bool, jacr: bool, site_id: usize) -> (Vec<MjtNum>, Vec<MjtNum>) {
        self.try_jac_site(jacp, jacr, site_id).unwrap()
    }

    /// Fallible version of [`MjData::jac_site`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `site_id` is out of range.
    pub fn try_jac_site(&self, jacp: bool, jacr: bool, site_id: usize) -> Result<(Vec<MjtNum>, Vec<MjtNum>), MjDataError> {
        let nsite = self.model.ffi().nsite;
        if site_id >= nsite as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "site_id", id: site_id, upper: nsite as usize });
        }
        let required_len = 3 * self.model.ffi().nv as usize;
        let mut jacp_vec = if jacp { vec![0 as MjtNum; required_len] } else { vec![] };
        let mut jacr_vec = if jacr { vec![0 as MjtNum; required_len] } else { vec![] };
        unsafe {
            mj_jacSite(
                self.model.ffi(), self.ffi(),
                if jacp { jacp_vec.as_mut_ptr() } else { ptr::null_mut() },
                if jacr { jacr_vec.as_mut_ptr() } else { ptr::null_mut() },
                site_id as i32,
            )
        };
        Ok((jacp_vec, jacr_vec))
    }

    /// Compute subtree angular momentum matrix.
    /// # Panics
    /// Panics when `body_id` is out of range. Use [`MjData::try_angmom_mat`] for a fallible alternative.
    pub fn angmom_mat(&mut self, body_id: usize) -> Vec<MjtNum> {
        self.try_angmom_mat(body_id).unwrap()
    }

    /// Fallible version of [`MjData::angmom_mat`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `body_id` is out of range.
    pub fn try_angmom_mat(&mut self, body_id: usize) -> Result<Vec<MjtNum>, MjDataError> {
        let mut mat = vec![0.0; 3 * self.model.ffi().nv as usize];
        self.try_angmom_mat_into(body_id, &mut mat)?;
        Ok(mat)
    }

    /// Same as [`MjData::angmom_mat`], except it writes the `3 * nv` elements into `mat`.
    /// Elements of `mat` above index `3 * nv` keep their previous values.
    /// # Panics
    /// Panics when `body_id` is out of range, or when `mat` holds fewer than `3 * nv` elements.
    /// Use [`MjData::try_angmom_mat_into`] for a fallible alternative.
    pub fn angmom_mat_into(&mut self, body_id: usize, mat: &mut [MjtNum]) {
        self.try_angmom_mat_into(body_id, mat).unwrap()
    }

    /// Fallible version of [`MjData::angmom_mat_into`].
    /// # Errors
    /// - Returns [`MjDataError::IndexOutOfBounds`] when `body_id` is out of range.
    /// - Returns [`MjDataError::BufferTooSmall`] when `mat.len() < 3 * nv`.
    pub fn try_angmom_mat_into(&mut self, body_id: usize, mat: &mut [MjtNum]) -> Result<(), MjDataError> {
        let nbody = self.model.ffi().nbody;
        if body_id >= nbody as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "body_id", id: body_id, upper: nbody as usize });
        }

        let required_len = 3 * self.model.ffi().nv as usize;
        if mat.len() < required_len {
            return Err(MjDataError::BufferTooSmall { name: "mat", got: mat.len(), needed: required_len });
        }

        // SAFETY: the guards above prove body_id is in range and mat holds at least the
        // 3 * nv elements that mj_angmomMat writes.
        unsafe { mj_angmomMat(self.model.ffi(), self.ffi_mut(), mat.as_mut_ptr(), body_id as i32) };
        Ok(())
    }

    /// Run all kinematics-like computations (kinematics, comPos, camlight, flex, tendon).
    pub fn forward_kinematics(&mut self) {
        unsafe { mj_fwdKinematics(self.model.ffi(), self.ffi_mut()) }
    }

    /// Compute object 6D velocity (rot:lin) in object-centered frame, world/local orientation.
    /// # Panics
    /// Panics when `obj_type` is unsupported or `obj_id` is out of range.
    /// Use [`MjData::try_object_velocity`] for a fallible alternative.
    pub fn object_velocity(&self, obj_type: MjtObjBase, obj_id: usize, flg_local: bool) -> [MjtNum; 6] {
        self.try_object_velocity(obj_type, obj_id, flg_local).unwrap()
    }

    /// Fallible version of [`MjData::object_velocity`].
    /// # Errors
    /// Returns:
    /// - [`MjDataError::UnsupportedObjectType`] when `obj_type` is not one of
    ///   `mjOBJ_BODY`, `mjOBJ_XBODY`, `mjOBJ_GEOM`, `mjOBJ_SITE`, `mjOBJ_CAMERA`.
    /// - [`MjDataError::IndexOutOfBounds`] when `obj_id` is out of range for the given type.
    pub fn try_object_velocity(&self, obj_type: MjtObjBase, obj_id: usize, flg_local: bool) -> Result<[MjtNum; 6], MjDataError> {
        let max_id = match obj_type {
            MjtObjBase::mjOBJ_BODY | MjtObjBase::mjOBJ_XBODY => self.model.ffi().nbody,
            MjtObjBase::mjOBJ_GEOM => self.model.ffi().ngeom,
            MjtObjBase::mjOBJ_SITE => self.model.ffi().nsite,
            MjtObjBase::mjOBJ_CAMERA => self.model.ffi().ncam,
            _ => return Err(MjDataError::UnsupportedObjectType(obj_type)),
        };
        if obj_id >= max_id as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "obj_id", id: obj_id, upper: max_id as usize });
        }
        let mut result: [MjtNum; 6] = [0.0; 6];
        unsafe {
            mj_objectVelocity(self.model.ffi(), self.ffi(), obj_type as i32, obj_id as i32, &mut result, flg_local as i32)
        };
        Ok(result)
    }

    /// Compute object 6D acceleration (rot:lin) in object-centered frame, world/local orientation.
    /// # Panics
    /// Panics when `obj_type` is unsupported or `obj_id` is out of range.
    /// Use [`MjData::try_object_acceleration`] for a fallible alternative.
    pub fn object_acceleration(&self, obj_type: MjtObjBase, obj_id: usize, flg_local: bool) -> [MjtNum; 6] {
        self.try_object_acceleration(obj_type, obj_id, flg_local).unwrap()
    }

    /// Fallible version of [`MjData::object_acceleration`].
    /// # Errors
    /// Returns:
    /// - [`MjDataError::UnsupportedObjectType`] when `obj_type` is not supported.
    /// - [`MjDataError::IndexOutOfBounds`] when `obj_id` is out of range for the given type.
    pub fn try_object_acceleration(&self, obj_type: MjtObjBase, obj_id: usize, flg_local: bool) -> Result<[MjtNum; 6], MjDataError> {
        let max_id = match obj_type {
            MjtObjBase::mjOBJ_BODY | MjtObjBase::mjOBJ_XBODY => self.model.ffi().nbody,
            MjtObjBase::mjOBJ_GEOM => self.model.ffi().ngeom,
            MjtObjBase::mjOBJ_SITE => self.model.ffi().nsite,
            MjtObjBase::mjOBJ_CAMERA => self.model.ffi().ncam,
            _ => return Err(MjDataError::UnsupportedObjectType(obj_type)),
        };
        if obj_id >= max_id as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "obj_id", id: obj_id, upper: max_id as usize });
        }
        let mut result: [MjtNum; 6] = [0.0; 6];
        unsafe {
            mj_objectAcceleration(self.model.ffi(), self.ffi(), obj_type as i32, obj_id as i32, &mut result, flg_local as i32)
        };
        Ok(result)
    }

    /// Returns smallest signed distance between two geoms and optionally the segment from geom1 to geom2.
    /// # Panics
    /// Panics when either geom id is `>= ngeom`. Use [`MjData::try_geom_distance`] for a fallible alternative.
    pub fn geom_distance(&mut self, geom1_id: usize, geom2_id: usize, dist_max: MjtNum, fromto: Option<&mut [MjtNum; 6]>) -> MjtNum {
        self.try_geom_distance(geom1_id, geom2_id, dist_max, fromto).unwrap()
    }

    /// Fallible version of [`MjData::geom_distance`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when either geom id is `>= ngeom`.
    pub fn try_geom_distance(&mut self, geom1_id: usize, geom2_id: usize, dist_max: MjtNum, fromto: Option<&mut [MjtNum; 6]>) -> Result<MjtNum, MjDataError> {
        let ngeom = self.model.ffi().ngeom;
        if geom1_id >= ngeom as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "geom1_id", id: geom1_id, upper: ngeom as usize });
        }
        if geom2_id >= ngeom as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "geom2_id", id: geom2_id, upper: ngeom as usize });
        }
        Ok(unsafe {
            mj_geomDistance(
                self.model.ffi(), self.ffi_mut(),
                geom1_id as i32, geom2_id as i32, dist_max,
                fromto.map_or(ptr::null_mut(), |x| x),
            )
        })
    }

    /// Map from body local to global Cartesian coordinates. Returns (global position, global orientation matrix).
    /// `sameframe` takes values from [`MjtSameFrame`]. Wraps `mj_local2Global`.
    /// # Panics
    /// Panics when `body_id` is out of range. Use [`MjData::try_local_to_global`] for a fallible alternative.
    pub fn local_to_global(&mut self, pos: &[MjtNum; 3], quat: &[MjtNum; 4], body_id: usize, sameframe: MjtSameFrame) -> ([MjtNum; 3], [MjtNum; 9]) {
        self.try_local_to_global(pos, quat, body_id, sameframe).unwrap()
    }

    /// Fallible version of [`MjData::local_to_global`].
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] when `body_id` is out of range.
    pub fn try_local_to_global(&mut self, pos: &[MjtNum; 3], quat: &[MjtNum; 4], body_id: usize, sameframe: MjtSameFrame) -> Result<([MjtNum; 3], [MjtNum; 9]), MjDataError> {
        let nbody = self.model.ffi().nbody;
        if body_id >= nbody as usize {
            return Err(MjDataError::IndexOutOfBounds { kind: "body_id", id: body_id, upper: nbody as usize });
        }
        let mut xpos: [MjtNum; 3] = [0.0; 3];
        let mut xmat: [MjtNum; 9] = [0.0; 9];
        unsafe {
            mj_local2Global(self.ffi_mut(), &mut xpos, &mut xmat, pos, quat, body_id as i32, sameframe as MjtByte)
        };
        Ok((xpos, xmat))
    }

    /// Intersect multiple rays emanating from a single point.
    /// Similar semantics to mj_ray, but `vec` is an array of (nray x 3) directions.
    /// If `normals_out` is `Some`, it must be a slice of `nray` elements filled with surface normals. Use `None` to skip normals.
    /// # Panics
    /// - Panics if `normals_out` length does not match `vec.len()`.
    /// - Panics if `vec` has more than [`i32::MAX`] rays, or if `bodyexclude` is larger than
    ///   [`i32::MAX`].
    ///
    /// Use [`MjData::try_multi_ray`] for a fallible alternative.
    #[allow(clippy::too_many_arguments)]
    pub fn multi_ray(
        &mut self, pnt: &[MjtNum; 3], vec: &[[MjtNum; 3]], geomgroup: Option<&[MjtByte; mjNGROUP as usize]>,
        flg_static: MjtBool, bodyexclude: Option<usize>, cutoff: MjtNum, normals_out: Option<&mut [[MjtNum; 3]]>
    ) -> (Vec<Option<usize>>, Vec<MjtNum>) {
        self.try_multi_ray(pnt, vec, geomgroup, flg_static, bodyexclude, cutoff, normals_out).unwrap()
    }

    /// Fallible version of [`MjData::multi_ray`].
    /// # Errors
    /// Returns [`MjDataError::LengthMismatch`] if `normals_out` length does not match `vec.len()`.
    /// # Panics
    /// Panics if `vec` has more than [`i32::MAX`] rays, or if `bodyexclude` is larger than
    /// [`i32::MAX`].
    #[allow(clippy::too_many_arguments)]
    pub fn try_multi_ray(
        &mut self, pnt: &[MjtNum; 3], vec: &[[MjtNum; 3]], geomgroup: Option<&[MjtByte; mjNGROUP as usize]>,
        flg_static: MjtBool, bodyexclude: Option<usize>, cutoff: MjtNum, normals_out: Option<&mut [[MjtNum; 3]]>
    ) -> Result<(Vec<Option<usize>>, Vec<MjtNum>), MjDataError> {
        let nray = vec.len();
        let nray_c = checked_c_len::<i32, _>(nray);
        if let Some(buf) = &normals_out
            && buf.len() != nray
        {
            return Err(MjDataError::LengthMismatch { name: "normals_out", expected: nray, got: buf.len() });
        }

        let mut geom_id_raw = vec![-1i32; nray];
        let mut distance = vec![0.0; nray];

        unsafe { mj_multiRay(
            self.model.ffi(), self.ffi_mut(), pnt,
            bytemuck::cast_slice::<[MjtNum; 3], MjtNum>(vec).as_ptr(),
            geomgroup.map_or(ptr::null(), |x| x.as_ptr()),
            flg_static, bodyexclude.map_or(-1, checked_c_len), geom_id_raw.as_mut_ptr(),
            distance.as_mut_ptr(),
            normals_out.map_or(ptr::null_mut(), |x| bytemuck::cast_slice_mut::<[MjtNum; 3], MjtNum>(x).as_mut_ptr()),
            nray_c, cutoff
        ) };

        let geom_id = geom_id_raw.into_iter().map(|id| if id == -1 { None } else { Some(id as usize) }).collect();
        Ok((geom_id, distance))
    }

    /// Intersect ray (pnt+x*vec, x>=0) with visible geoms, except geoms in bodyexclude.
    /// Returns `(geomid, distance)` where distance is -1 if no intersection.
    /// If `normal_out` is `Some`, it will be filled with the surface normal at the intersection.
    /// `geomgroup` and `flg_static` are as in mjvOption; pass `None` for `geomgroup` to skip group exclusion.
    /// A `vec` shorter than `mjMINVAL` reports no intersection.
    ///
    /// # Panics
    /// Panics if `bodyexclude` is larger than [`i32::MAX`].
    pub fn ray(
        &mut self, pnt: &[MjtNum; 3], vec: &[MjtNum; 3],
        geomgroup: Option<&[MjtByte; mjNGROUP as usize]>, flg_static: MjtBool, bodyexclude: Option<usize>,
        normal_out: Option<&mut [MjtNum; 3]>
    ) -> (Option<usize>, MjtNum) {
        // mj_ray raises mjERROR, which ends the process, before it reads anything else. mj_multiRay
        // answers the same direction with "no intersection", which this returns instead.
        if mju_norm_3(vec) < mjMINVAL {
            if let Some(normal) = normal_out {
                *normal = [0.0; 3];
            }
            return (None, -1.0);
        }

        // `normal_out` is a fixed-size array; nothing to validate at runtime here.
        let mut geom_id_raw = -1i32;
        let dist = unsafe { mj_ray(
            self.model.ffi(), self.ffi(),
            pnt, vec,
            geomgroup.map_or(ptr::null(), |x| x.as_ptr()),
            flg_static, bodyexclude.map_or(-1, checked_c_len), &mut geom_id_raw,
            normal_out.map_or(ptr::null_mut(), |x| x)
        ) };
        let geom_id = if geom_id_raw == -1 { None } else { Some(geom_id_raw as usize) };
        (geom_id, dist)
    }

    /// Intersect ray with visible flexes.
    /// Return distance to nearest surface, or -1 if no intersection.
    /// If `vertid` is `Some`, it will be filled with the id of the nearest vertex.
    /// If `normal_out` is `Some`, it will be filled with the surface normal at the intersection.
    /// `flex_layer`, `flg_vert`, `flg_edge`, `flg_face`, `flg_skin` and `flexid` control what and where to intersect.
    ///
    /// # Panics
    /// Panics if `flexid` is out of bounds (must be `0 <= flexid < nflex`).
    ///
    /// Use [`MjData::try_ray_flex`] for a fallible alternative.
    #[allow(clippy::too_many_arguments)]
    pub fn ray_flex(
        &self, flex_layer: i32, flg_vert: MjtBool, flg_edge: MjtBool, flg_face: MjtBool, flg_skin: MjtBool, flexid: usize,
        pnt: &[MjtNum; 3], vec: &[MjtNum; 3],
        vertid: Option<&mut i32>, normal_out: Option<&mut [MjtNum; 3]>
    ) -> MjtNum {
        self.try_ray_flex(flex_layer, flg_vert, flg_edge, flg_face, flg_skin, flexid, pnt, vec, vertid, normal_out).unwrap()
    }

    /// Intersect ray with flex, returning the distance or -1.0 if no intersection.
    ///
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] if `flexid >= nflex`.
    ///
    /// Use [`MjData::ray_flex`] for a panicking alternative.
    #[allow(clippy::too_many_arguments)]
    pub fn try_ray_flex(
        &self, flex_layer: i32, flg_vert: MjtBool, flg_edge: MjtBool, flg_face: MjtBool, flg_skin: MjtBool, flexid: usize,
        pnt: &[MjtNum; 3], vec: &[MjtNum; 3],
        vertid: Option<&mut i32>, normal_out: Option<&mut [MjtNum; 3]>
    ) -> Result<MjtNum, MjDataError> {
        let nflex = self.model.ffi().nflex as usize;
        if flexid >= nflex {
            return Err(MjDataError::IndexOutOfBounds { kind: "flexid", id: flexid, upper: nflex });
        }
        Ok(unsafe { mj_rayFlex(
            self.model.ffi(), self.ffi(),
            flex_layer, flg_vert, flg_edge, flg_face, flg_skin, flexid as i32,
            pnt, vec,
            vertid.map_or(ptr::null_mut(), |x| x), normal_out.map_or(ptr::null_mut(), |x| x)
        ) })
    }

    /// Copies data state from `src` to `self` based on the specified `spec` combination of `mjtState` flags.
    ///
    /// # Errors
    /// Returns [`MjDataError::IncompatibleModel`] if `src` was created from a model that is not
    /// compatible with this data's model (see [`MjModel::is_compatible_with_model`]).
    ///
    /// # Panics
    /// Panics if `spec` is not below `1 << mjNSTATE`.
    pub fn copy_state_from_data<N: ModelType>(&mut self, src: &MjData<N>, spec: u32) -> Result<(), MjDataError> {
        // MuJoCo ends the process through mjERROR for an unknown bit.
        assert!(spec < 1 << mjtState::mjNSTATE as u32, "state spec {spec:#x} has an unknown bit");
        if !self.model.is_compatible_with_model(&src.model) {
            return Err(MjDataError::IncompatibleModel {
                source: Arc::clone(src.model.layout()),
                destination: Arc::clone(self.model.layout()),
            });
        }
        unsafe {
            mj_copyState(self.model.ffi(), src.ffi(), self.ffi_mut(), spec as i32);
        }
        Ok(())
    }

    /// Intersect ray with hfield.
    /// Returns the distance to the intersection, or -1.0 if no intersection.
    /// # Note
    /// The geom must be of type `mjGEOM_HFIELD`; for any other type MuJoCo reports an error and
    /// stops the process.
    ///
    /// # Panics
    /// Panics if `geom_id` is out of bounds (must be `0 <= geom_id < ngeom`).
    ///
    /// Use [`MjData::try_ray_hfield`] for a fallible alternative.
    pub fn ray_hfield(
        &self, geom_id: usize, pnt: &[MjtNum; 3], vec: &[MjtNum; 3], normal_out: Option<&mut [MjtNum; 3]>
    ) -> MjtNum {
        self.try_ray_hfield(geom_id, pnt, vec, normal_out).unwrap()
    }

    /// Intersect ray with hfield, returning the distance or -1.0 if no intersection.
    /// # Note
    /// The geom must be of type `mjGEOM_HFIELD`; for any other type MuJoCo reports an error and
    /// stops the process.
    ///
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] if `geom_id >= ngeom`.
    ///
    /// Use [`MjData::ray_hfield`] for a panicking alternative.
    pub fn try_ray_hfield(
        &self, geom_id: usize, pnt: &[MjtNum; 3], vec: &[MjtNum; 3], normal_out: Option<&mut [MjtNum; 3]>
    ) -> Result<MjtNum, MjDataError> {
        let ngeom = self.model.ffi().ngeom as usize;
        if geom_id >= ngeom {
            return Err(MjDataError::IndexOutOfBounds { kind: "geom_id", id: geom_id, upper: ngeom });
        }
        Ok(unsafe {
            mj_rayHfield(self.model.ffi(), self.ffi(), geom_id as i32, pnt, vec, normal_out.map_or(ptr::null_mut(), |x| x))
        })
    }

    /// Intersect ray with mesh.
    /// Returns the distance to the intersection, or -1.0 if no intersection.
    /// # Note
    /// The geom must be of type `mjGEOM_MESH`; for any other type MuJoCo reports an error and
    /// stops the process.
    ///
    /// # Panics
    /// Panics if `geom_id` is out of bounds (must be `0 <= geom_id < ngeom`).
    ///
    /// Use [`MjData::try_ray_mesh`] for a fallible alternative.
    pub fn ray_mesh(
        &mut self, geom_id: usize, pnt: &[MjtNum; 3], vec: &[MjtNum; 3], normal_out: Option<&mut [MjtNum; 3]>
    ) -> MjtNum {
        self.try_ray_mesh(geom_id, pnt, vec, normal_out).unwrap()
    }

    /// Intersect ray with mesh, returning the distance or -1.0 if no intersection.
    /// # Note
    /// The geom must be of type `mjGEOM_MESH`; for any other type MuJoCo reports an error and
    /// stops the process.
    ///
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] if `geom_id >= ngeom`.
    ///
    /// Use [`MjData::ray_mesh`] for a panicking alternative.
    pub fn try_ray_mesh(
        &mut self, geom_id: usize, pnt: &[MjtNum; 3], vec: &[MjtNum; 3], normal_out: Option<&mut [MjtNum; 3]>
    ) -> Result<MjtNum, MjDataError> {
        let ngeom = self.model.ffi().ngeom as usize;
        if geom_id >= ngeom {
            return Err(MjDataError::IndexOutOfBounds { kind: "geom_id", id: geom_id, upper: ngeom });
        }
        Ok(unsafe {
            mj_rayMesh(self.model.ffi(), self.ffi(), geom_id as i32, pnt, vec, normal_out.map_or(ptr::null_mut(), |x| x))
        })
    }

    /// Apply Cartesian force and torque to a point on a body, and add the result to `qfrc_target`.
    ///
    /// # Errors
    /// Returns [`MjDataError::IndexOutOfBounds`] if `body` is not a valid body
    /// index, or [`MjDataError::BufferTooSmall`] if `qfrc_target` is shorter
    /// than `nv`.
    pub fn apply_ft(
        &mut self,
        force: &[MjtNum; 3],
        torque: &[MjtNum; 3],
        point: &[MjtNum; 3],
        body: usize,
        qfrc_target: &mut [MjtNum],
    ) -> Result<(), MjDataError> {
        let nbody = self.model.ffi().nbody;
        if body >= nbody as usize {
            return Err(MjDataError::IndexOutOfBounds {
                kind: "body",
                id: body,
                upper: nbody as usize,
            });
        }
        let nv = self.model.ffi().nv as usize;
        if qfrc_target.len() < nv {
            return Err(MjDataError::BufferTooSmall {
                name: "qfrc_target",
                got: qfrc_target.len(),
                needed: nv,
            });
        }
        unsafe {
            mj_applyFT(self.model.ffi(), self.ffi_mut(), force, torque, point, body as i32, qfrc_target.as_mut_ptr());
        }
        Ok(())
    }

    /// Reads data's state into `destination`. The `spec` parameter is a bit mask of [`MjtState`] elements,
    /// which controls what state gets copied. The `destination` parameter is a mutable
    /// slice to the location into which the state will be written.
    /// Wraps [`mj_getState`].
    ///
    /// # Note
    /// The `destination` buffer is allowed to be larger than the
    /// actual state length, and may thus contain old information.
    /// Only the first `state_size` elements of `destination` are updated by this function;
    /// any remaining elements in the buffer are left unchanged. This was done for possible
    /// performance improvements, where one array may hold different parts of simulation state
    /// at different times.
    ///
    /// You can use the returned number of [`MjtNum`] elements written to `destination`
    /// to create a subslice containing only the updated information.
    ///
    /// # Returns
    /// Number of [`MjtNum`] elements written to `destination`.
    ///
    /// # Panics
    /// A panic will occur if `destination` is smaller than [`MjModel::state_size`] with `spec` passed as parameter.
    /// A panic will also occur if `spec` is not below `1 << mjNSTATE`.
    /// Use [`MjData::try_read_state_into`] for a fallible alternative.
    pub fn read_state_into(&self, spec: u32, destination: &mut [MjtNum]) -> usize {
        self.try_read_state_into(spec, destination)
            .unwrap()
    }

    /// Fallible version of [`MjData::read_state_into`].
    ///
    /// # Errors
    /// Returns [`MjDataError::BufferTooSmall`] if `destination` is smaller than
    /// the state size required by `spec`.
    ///
    /// # Panics
    /// Panics if `spec` is not below `1 << mjNSTATE`.
    ///
    /// On success, returns the number of [`MjtNum`] elements written.
    pub fn try_read_state_into(&self, spec: u32, destination: &mut [MjtNum]) -> Result<usize, MjDataError> {
        let state_size = self.model.state_size(spec);
        if destination.len() < state_size {
            return Err(MjDataError::BufferTooSmall {
                name: "destination",
                got: destination.len(),
                needed: state_size,
            });
        }
        unsafe {
            mj_getState(self.model.ffi(), self.ffi(), destination.as_mut_ptr(), spec as i32);
        }
        Ok(state_size)
    }

    /// Same as [`MjData::read_state_into`], except it allocates
    /// and returns new boxed data containing the state.
    ///
    /// # Panics
    /// Panics if `spec` is not below `1 << mjNSTATE`.
    pub fn state(&self, spec: u32) -> Box<[MjtNum]> {
        let mut destination = vec![0.0; self.model.state_size(spec)].into_boxed_slice();
        Self::read_state_into(self, spec, &mut destination);
        destination
    }

    /// Sets the `state` to [`MjData`]. Wraps [`mj_setState`].
    /// The `state` is an array containing the state to write, based on the `spec`
    /// bitmask of elements [`MjtState`].
    ///
    /// # Note
    /// The size of `state` is allowed to be larger. This was done to allow a preallocated
    /// buffer to store any possible state based on `spec`, without having to query the size
    /// every time. This benefits performance in some cases.
    ///
    /// # Errors
    /// - [`MjDataError::BufferTooSmall`] if `state` is smaller than the length required by `spec`.
    /// - [`MjDataError::InvalidHistoryCursor`] if `spec` selects [`MjtState::mjSTATE_HISTORY`]
    ///   and a cursor slot in `state` lies outside `0..nsample` for its buffer. The history
    ///   buffer keeps its previous contents; every other selected component stays written.
    ///
    /// # Panics
    /// Panics if `spec` is not below `1 << mjNSTATE`.
    pub fn set_state(&mut self, state: &[MjtNum], spec: u32) -> Result<(), MjDataError> {
        let required_len = self.model.state_size(spec);
        if state.len() < required_len {
            return Err(MjDataError::BufferTooSmall {
                name: "state",
                got: state.len(),
                needed: required_len,
            });
        }
        // The history payload carries the ring-buffer cursors, which C indexes with
        // `(cursor + 1 + logical) % nsample`. C's `%` keeps the sign of its left operand, so an
        // out-of-range cursor becomes a negative index. Keep the old buffer to undo such a write.
        let previous = (spec & MjtState::mjSTATE_HISTORY as u32 != 0).then(|| self.history().to_vec());
        unsafe {
            mj_setState(self.model.ffi(), self.ffi_mut(), state.as_ptr(), spec as i32);
        }
        if let Some(previous) = previous
            && let Some((kind, id, nsample)) = self.history_cursor_fault()
        {
            // SAFETY: `previous` is this data's own history buffer, saved above, so it is exactly
            // `nhistory` long and holds values MuJoCo itself wrote.
            unsafe { self.history_mut() }.copy_from_slice(&previous);
            return Err(MjDataError::InvalidHistoryCursor { kind, id, nsample });
        }
        Ok(())
    }

    /// Returns the first history buffer whose cursor slot is outside `0..nsample`, as
    /// `(kind, id, nsample)`, or `None` when every cursor is valid.
    ///
    /// The cursor sits at offset 1 of each buffer, after the user slot.
    fn history_cursor_fault(&self) -> Option<(&'static str, usize, usize)> {
        let history = self.history();
        let fault = |kind, spec: &[[i32; 2]], adr: &[i32]| {
            spec.iter().zip(adr).enumerate().find_map(|(id, (sample, &address))| {
                let nsample = sample[0];
                if nsample <= 0 || address < 0 {
                    return None;
                }
                let cursor = *history.get(address as usize + 1)?;
                let valid = cursor.fract() == 0.0 && cursor >= 0.0 && cursor <= f64::from(nsample - 1);
                (!valid).then_some((kind, id, nsample as usize))
            })
        };
        fault("actuator", self.model.actuator_history(), self.model.actuator_historyadr())
            .or_else(|| fault("sensor", self.model.sensor_history(), self.model.sensor_historyadr()))
    }


    /// Convert sparse inertia matrix into full (i.e. dense) matrix. Wraps [`mj_fullM`].
    ///
    /// # Errors
    /// Returns [`MjDataError::BufferTooSmall`] if `dst.len() < nv * nv`.
    pub fn full_m(&self, dst: &mut [MjtNum]) -> Result<(), MjDataError> {
        let nv = self.model.ffi().nv as usize;
        let needed = nv * nv;
        if dst.len() < needed {
            return Err(MjDataError::BufferTooSmall { name: "dst", got: dst.len(), needed });
        }
        unsafe { mj_fullM(self.model.ffi(), self.ffi(), dst.as_mut_ptr()) };
        Ok(())
    }

    /// Create a thread pool with `nthread` worker threads. Wraps [`mju_threadpool`].
    pub fn set_threadpool(&mut self, nthread: i32) {
        unsafe { mju_threadpool(self.ffi_mut(), nthread) }
    }

    /// Copy [`MjData`] to `destination`, skipping large computed arrays not required for
    /// visualization: the mass and factorization matrices (`crb`, `M`, `qLD`, `qH`, `qDeriv`,
    /// `qLU`) and the sparse constraint Jacobian blocks (`efc_J_*`, `efc_Y_*`, `efc_AR_*`).
    /// Wraps [`mjv_copyData`].
    ///
    /// # Note
    /// MuJoCo reports an error and stops the process when this data's stack is in use.
    ///
    /// # Errors
    /// Returns [`MjDataError::IncompatibleModel`] if `destination` was created from a model that
    /// is not compatible with this data's model (see [`MjModel::is_compatible_with_model`]).
    pub fn copy_visual_to<N: ModelType>(&self, destination: &mut MjData<N>) -> Result<(), MjDataError> {
        if !self.model.is_compatible_with_model(&destination.model) {
            return Err(MjDataError::IncompatibleModel {
                source: Arc::clone(self.model.layout()),
                destination: Arc::clone(destination.model.layout()),
            });
        }
        unsafe {
            mjv_copyData(destination.ffi_mut(), self.model.ffi(), self.ffi());
        }
        Ok(())
    }

    /// Copy [`MjData`] to `destination` in full.
    /// Wraps [`mj_copyData`].
    ///
    /// # Note
    /// MuJoCo reports an error and stops the process when this data's stack is in use.
    ///
    /// # Errors
    /// Returns [`MjDataError::IncompatibleModel`] if `destination` was created from a model that
    /// is not compatible with this data's model (see [`MjModel::is_compatible_with_model`]).
    pub fn copy_to<N: ModelType>(&self, destination: &mut MjData<N>) -> Result<(), MjDataError> {
        if !self.model.is_compatible_with_model(&destination.model) {
            return Err(MjDataError::IncompatibleModel {
                source: Arc::clone(self.model.layout()),
                destination: Arc::clone(destination.model.layout()),
            });
        }
        unsafe {
            mj_copyData(destination.ffi_mut(), self.model.ffi(), self.ffi());
        }
        Ok(())
    }

    /// Returns a direct mutable pointer to the underlying C data struct.
    /// Only for internal use by viewer code that passes the pointer to C++ FFI.
    #[cfg(feature = "cpp-viewer")]
    pub(crate) fn as_raw_ptr(&self) -> *mut mjData {
        self.data.as_ptr()
    }
}


/// Some public attribute methods.
impl<M: ModelType> MjData<M> {
    /// Reference to the wrapped FFI struct.
    pub fn ffi(&self) -> &mjData {
        // SAFETY: self.data is a valid non-null mjData pointer for the lifetime of self
        // (struct invariant).
        unsafe { self.data.as_ref() }
    }

    /// Mutable reference to the wrapped FFI struct.
    ///
    /// # Safety
    /// Modifying the underlying FFI struct directly can break the invariants
    /// upheld by the `mujoco-rs` wrappers and cause undefined behavior.
    pub unsafe fn ffi_mut(&mut self) -> &mut mjData {
        unsafe { self.data.as_mut() }
    }

    /// Returns a reference to data's [`MjModel`].
    ///
    /// See also [`model_mut`](MjData::model_mut) for mutable access
    /// (requires `M: ModelTypeMut`).
    pub fn model(&self) -> &MjModel {
        &self.model
    }

    /// Returns an immutable reference to the model physics options.
    pub fn model_opt(&self) -> &MjOption {
        self.model.opt()
    }

    /// Returns an immutable reference to the model visualization options.
    pub fn model_vis(&self) -> &MjVisual {
        self.model.vis()
    }

    /// Returns an immutable reference to the model statistics.
    pub fn model_stat(&self) -> &MjStatistic {
        self.model.stat()
    }

    /// Returns a clone of the stored model.
    /// Unlike [`model`](Self::model), this returns
    /// the inferred `M` type (cloned).
    pub fn model_clone(&self) -> M where M: Clone {
        self.model.clone()
    }

    getter_setter! {get, [
        [ffi] narena: MjtSize; "size of the arena in bytes (inclusive of the stack).";
        [ffi] nbuffer: MjtSize; "size of main buffer in bytes.";
        [ffi] nplugin: i32; "number of plugin instances.";
        [ffi] maxuse_stack: MjtSize; "maximum stack allocation in bytes (mutable).";
        [ffi] maxuse_arena: MjtSize; "maximum arena allocation in bytes.";
        [ffi] maxuse_con: i32; "maximum number of contacts.";
        [ffi] maxuse_efc: i32; "maximum number of scalar constraints.";
        [ffi] ncon: i32; "number of detected contacts.";
        [ffi] ne: i32; "number of equality constraints.";
        [ffi] nf: i32; "number of friction constraints.";
        [ffi] nl: i32; "number of limit constraints.";
        [ffi] nefc: i32; "number of constraints.";
        [ffi] nJ: i32; "number of non-zeros in constraint Jacobian.";
        [ffi] nefmK: i32; "number of non-zeros in effective-stiffness CSR.";
        [ffi] nefmcon: i32; "packed length of the contact rank-1 rows.";
        [ffi] nefmconK: i32; "size of efm_conK (packed aggregated contact CSR).";
        [ffi] nefmT: i32; "number of tendons with terms in the metric.";
        [ffi] nefmA: i32; "number of actuators with terms in the metric.";
        [ffi] nefmdof: i32; "number of covered vertex triples in the effective metric.";
        [ffi] nefmL: i32; "size of efm_L (packed Cholesky factor or island lists).";
        [ffi] nY: i32; "number of non-zeros in constraint inverse inertia square root.";
        [ffi] nA: i32; "number of non-zeros in constraint inverse inertia matrix.";
        [ffi] nisland: i32; "number of detected constraint islands.";
        [ffi] nidof: i32; "number of dofs in all islands.";
        [ffi] ntree_awake: i32; "number of awake trees.";
        [ffi] nbody_awake: i32; "number of awake dynamic and static bodies.";
        [ffi] nparent_awake: i32; "number of bodies with awake parents.";
        [ffi] nv_awake: i32; "number of awake dofs.";
        [ffi] signature: u64; "compilation signature.";
    ]}

    /// Returns the memory layout snapshot of the model this data belongs to.
    pub(crate) fn layout(&self) -> &Arc<MjModelLayout> {
        self.model.layout()
    }

    /// Returns the number of initialized entries in `efc_J`.
    fn efc_j_len(&self) -> usize {
        // Dense mode sizes nJ by the counted rows, but MuJoCo skips an empty non-contact row;
        // sparse nJ never exceeds nefc * nv.
        let nefc_nv = (self.ffi().nefc as usize).strict_mul(self.model.ffi().nv as usize);
        (self.ffi().nJ as usize).min(nefc_nv)
    }

    getter_setter! {get, [
        [ffi] efm_active: i32; "effective metric M+K: 0 off, 1 on, 2 on with general flex CSR.";
    ]}

    getter_setter! {get, [
        [ffi] flg_energypos: MjtBool; "has mj_energyPos been called.";
        [ffi] flg_energyvel: MjtBool; "has mj_energyVel been called.";
        [ffi] flg_subtreevel: MjtBool; "has mj_subtreeVel been called.";
        [ffi] flg_rnepost: MjtBool; "has mj_rnePostConstraint been called.";
    ]}

    getter_setter! {with, get, set, [
        [ffi, ffi_mut] time: MjtNum; "simulation time.";
        [ffi, ffi_mut] threadlock: MjtBool; "disable stack freeing during threaded execution.";
    ]}

    getter_setter! {with, get, [
        [ffi, ffi_mut] energy: &[MjtNum; 2]; "potential, kinetic energy.";
    ]}

    getter_setter! {
        get, [
            [ffi, ffi_mut] solver: &[MjSolverStat; mjNISLAND as usize * mjNSOLVER as usize]; "solver statistics per island, per iteration.";
            [ffi, ffi_mut] solver_niter: &[i32; mjNISLAND as usize]; "number of solver iterations, per island.";
            [ffi, ffi_mut] solver_nnz: &[i32; mjNISLAND as usize]; "number of nonzeros in solver matrix, per island.";
            [ffi, ffi_mut] solver_fwdinv: &[MjtNum; 2]; "forward-inverse comparison: qfrc, efc.";
            [ffi, ffi_mut] warning: &[MjWarningStat; MjtWarning::mjNWARNING as usize]; "warning statistics (mutable).";
            [ffi, ffi_mut] timer: &[MjTimerStat; MjtTimer::mjNTIMER as usize]; "timer statistics.";
        ]
    }
}

impl<M: ModelTypeMut> MjData<M> {
    /// Returns a mutable reference to data's [`MjModel`].
    ///
    /// This is useful for modifying the physics parameters of the model
    /// (e.g., timestep, gravity) without having to rebuild the simulation.
    ///
    /// **Not all model parameters are safe to change at runtime.**
    /// See [MuJoCo's documentation](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#mjmodel-changes)
    /// for a list of parameters that are safe to change.
    ///
    /// Only available when the inner model type `M` implements [`ModelTypeMut`]
    /// (e.g., `Box<MjModel>`, `&mut MjModel`).
    /// Shared-ownership types such as `Arc<MjModel>` do not provide mutable
    /// access; use [`swap_model`](MjData::swap_model) instead.
    /// 
    /// # Safety
    /// This method is marked unsafe as the owned model can be swapped entirely without any compatibility
    /// checks.
    /// 
    /// It is the caller's responsibility to ensure that every size of a changed or swapped model
    /// stays equal, and that every index, count and address table stays in bounds for the buffers
    /// of this data, and that each plugin instance keeps its plugin, as for
    /// [`MjData::swap_model_unchecked`].
    /// 
    /// For safe swapping consider [`MjData::swap_model`] or [`MjData::try_swap_model`] for a fallible alternative.
    ///
    /// # Example
    /// ```rust
    /// # use mujoco_rs::prelude::{MjModel, MjData};
    /// let model = Box::new(MjModel::from_xml_string("<mujoco/>").unwrap());
    /// let mut data = MjData::new(model);
    /// unsafe { data.model_mut() }.opt_mut().timestep = 0.001;
    /// unsafe { data.model_mut() }.opt_mut().gravity[2] = -5.0;
    /// ```
    pub unsafe fn model_mut(&mut self) -> &mut MjModel {
        &mut self.model
    }

    /// Returns a mutable reference to [`MjModel::opt_mut`] without allowing unsafe
    /// modifications to the rest of the [`MjModel`].
    /// 
    /// Immutable references can be made through [`MjData::model_opt`].
    /// 
    /// Can be used to modify the physics parameters.
    /// # Example
    /// ```rust
    /// # use mujoco_rs::prelude::{MjModel, MjData};
    /// let model = Box::new(MjModel::from_xml_string("<mujoco/>").unwrap());
    /// let mut data = MjData::new(model);
    /// data.model_opt_mut().timestep = 0.001;
    /// data.model_opt_mut().gravity[2] = -5.0;
    /// ```
    pub fn model_opt_mut(&mut self) -> &mut MjOption {
        self.model.opt_mut()
    }

    /// Returns a mutable reference to [`MjModel::vis_mut`] without allowing unsafe
    /// modifications to the rest of the [`MjModel`].
    /// 
    /// Immutable references can be made through [`MjData::model_vis`].
    /// 
    /// Can be used to modify the visualization parameters.
    /// # Example
    /// ```rust
    /// # use mujoco_rs::prelude::{MjModel, MjData};
    /// let model = Box::new(MjModel::from_xml_string("<mujoco/>").unwrap());
    /// let mut data = MjData::new(model);
    /// data.model_vis_mut().headlight.ambient = [0.0, 0.0, 0.0];
    /// data.model_vis_mut().headlight.active = 1;
    /// ```
    pub fn model_vis_mut(&mut self) -> &mut MjVisual {
        self.model.vis_mut()
    }

    /// Returns a mutable reference to [`MjModel::stat_mut`] without allowing unsafe
    /// modifications to the rest of the [`MjModel`].
    /// 
    /// Immutable references can be made through [`MjData::model_stat`].
    /// 
    /// Can be used to modify the model statistics.
    /// # Example
    /// ```rust
    /// # use mujoco_rs::prelude::{MjModel, MjData};
    /// let model = Box::new(MjModel::from_xml_string("<mujoco/>").unwrap());
    /// let mut data = MjData::new(model);
    /// data.model_stat_mut().center = [0.0, 0.0, 0.5];
    /// ```
    pub fn model_stat_mut(&mut self) -> &mut MjStatistic {
        self.model.stat_mut()
    }

    /// Set constant fields of mjModel, corresponding to qpos0 configuration.
    /// This needs to be called after some of model's parameters were changed
    /// directly through the [`MjModel`] this data owns.
    /// 
    /// This method is a wrapper for [`mj_setConst`].
    /// 
    /// # Note
    /// MuJoCo aborts the process through `mjERROR` when the model is inconsistent.
    /// See [MuJoCo's documentation](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#mjmodel-changes)
    /// for information about safety of model changes.
    pub fn set_const(&mut self) {
        // SAFETY: All modifications are local to the owned data.
        // No Rust data is written, thus no worry about borrow-checker rules.
        unsafe {
            mj_setConst(self.model.ffi_mut(), self.ffi_mut());
        }
    }

    /// Copy current state to the `k`-th model keyframe. This is a wrapper for [`mj_setKeyframe`].
    /// # Errors
    /// [`MjDataError::IndexOutOfBounds`] when `k` is equal or greater to [`MjModel::nkey`].
    pub fn save_keyframe(&mut self, k: usize) -> Result<(), MjDataError> {
        let nkey = self.model.nkey() as usize;
        if k >= nkey {
            return Err(MjDataError::IndexOutOfBounds { kind: "keyframe_id", id: k, upper: nkey });
        }

        // SAFETY: `k` is below `nkey` due to above check returning early. No other problems can occur.
        unsafe {
            mj_setKeyframe(self.model.ffi_mut(), self.ffi(), k as i32)
        }

        Ok(())
    }
}

/// Arrays of dynamic size.
impl<M: ModelType> MjData<M> {
    array_slice_dyn! {
        probe = probe_dynamic_arrays;
        qpos: &[MjtNum; "position"; model.ffi().nq],
        qvel: &[MjtNum; "velocity"; model.ffi().nv],
        act: &[MjtNum; "actuator activation"; model.ffi().na],
        (mut = unsafe) history: &[MjtNum; "history buffer"; model.ffi().nhistory],
        plastic: &[MjtNum; "plastic state"; model.ffi().nplastic],
        qacc_warmstart: &[MjtNum; "acceleration used for warmstart"; model.ffi().nv],
        plugin_state: &[MjtNum; "plugin state"; model.ffi().npluginstate],
        ctrl: &[MjtNum; "control"; model.ffi().nu],
        qfrc_applied: &[MjtNum; "applied generalized force"; model.ffi().nv],
        xfrc_applied: &[[MjtNum; 6] [force]; "applied Cartesian force/torque"; model.ffi().nbody],
        eq_active: &[MjtBool; "enable/disable constraints"; model.ffi().neq],
        mocap_pos: &[[MjtNum; 3] [force]; "positions of mocap bodies"; model.ffi().nmocap],
        mocap_quat: &[[MjtNum; 4] [force]; "orientations of mocap bodies"; model.ffi().nmocap],
        qacc: &[MjtNum; "acceleration"; model.ffi().nv],
        act_dot: &[MjtNum; "time-derivative of actuator activation"; model.ffi().na],
        userdata: &[MjtNum; "user data, not touched by engine"; model.ffi().nuserdata],
        sensordata: &[MjtNum; "sensor data array"; model.ffi().nsensordata],
        (mut = unsafe) tree_asleep: &[i32; "<0: awake; >=0: index cycle of sleeping trees"; model.ffi().ntree],
        xpos: &[[MjtNum; 3] [force]; "Cartesian position of body frame"; model.ffi().nbody],
        xquat: &[[MjtNum; 4] [force]; "Cartesian orientation of body frame"; model.ffi().nbody],
        xmat: &[[MjtNum; 9] [force]; "Cartesian orientation of body frame"; model.ffi().nbody],
        xipos: &[[MjtNum; 3] [force]; "Cartesian position of body com"; model.ffi().nbody],
        xiquat: &[[MjtNum; 4] [force]; "Cartesian orientation of body inertia"; model.ffi().nbody],
        ximat: &[[MjtNum; 9] [force]; "Cartesian orientation of body inertia"; model.ffi().nbody],
        xanchor: &[[MjtNum; 3] [force]; "Cartesian position of joint anchor"; model.ffi().njnt],
        xaxis: &[[MjtNum; 3] [force]; "Cartesian joint axis"; model.ffi().njnt],
        geom_xpos: &[[MjtNum; 3] [force]; "Cartesian geom position"; model.ffi().ngeom],
        geom_xquat: &[[MjtNum; 4] [force]; "Cartesian geom orientation"; model.ffi().ngeom],
        geom_xmat: &[[MjtNum; 9] [force]; "Cartesian geom orientation"; model.ffi().ngeom],
        site_xpos: &[[MjtNum; 3] [force]; "Cartesian site position"; model.ffi().nsite],
        site_xquat: &[[MjtNum; 4] [force]; "Cartesian site orientation"; model.ffi().nsite],
        site_xmat: &[[MjtNum; 9] [force]; "Cartesian site orientation"; model.ffi().nsite],
        cam_xpos: &[[MjtNum; 3] [force]; "Cartesian camera position"; model.ffi().ncam],
        cam_xmat: &[[MjtNum; 9] [force]; "Cartesian camera orientation"; model.ffi().ncam],
        light_xpos: &[[MjtNum; 3] [force]; "Cartesian light position"; model.ffi().nlight],
        light_xdir: &[[MjtNum; 3] [force]; "Cartesian light direction"; model.ffi().nlight],
        subtree_com: &[[MjtNum; 3] [force]; "center of mass of each subtree"; model.ffi().nbody],
        cdof: &[[MjtNum; 6] [force]; "com-based motion axis of each dof (rot:lin)"; model.ffi().nv],
        cinert: &[[MjtNum; 10] [force]; "com-based body inertia and mass"; model.ffi().nbody],
        flexvert_xpos: &[[MjtNum; 3] [force]; "Cartesian flex vertex positions"; model.ffi().nflexvert],
        flexelem_aabb: &[[MjtNum; 6] [force]; "flex element bounding boxes (center, size)"; model.ffi().nflexelem],
        flexelem_krot: &[MjtNum; "corotated element stiffness (implicit only)"; model.ffi().nflexstiffness],
        flex_hessian_valid: &[MjtBool; "Cartesian stretch Hessian cache is current"; model.ffi().nflex],
        flexvert_hessian: &[[MjtNum; 6] [force]; "symmetric diagonal Hessian blocks"; model.ffi().nflexvert],
        flexedge_hessian: &[[MjtNum; 9] [force]; "oriented off-diagonal Hessian blocks"; model.ffi().nflexedge],
        flexedge_J: &[MjtNum; "flex edge Jacobian"; model.ffi().nJfe],
        flexedge_length: &[MjtNum; "flex edge lengths"; model.ffi().nflexedge],
        bvh_aabb_dyn: &[[MjtNum; 6] [force]; "global bounding box (center, size)"; model.ffi().nbvhdynamic],
        flexvert_lambda: &[MjtNum; "weighted sum of flex contact multipliers"; model.ffi().nflexvert],
        flexvert_conage: &[i32; "flex contact age: <0 loaded, >0 steps since"; model.ffi().nflexvert],
        (mut = unsafe) ten_wrapadr: &[i32; "start address of tendon's path"; model.ffi().ntendon],
        (mut = unsafe) ten_wrapnum: &[i32; "number of wrap points in path"; model.ffi().ntendon],
        ten_J: &[MjtNum; "tendon Jacobian"; model.ffi().nJten],
        ten_Jslip: &[MjtNum; "frictional bend slip Jacobians"; model.ffi().nJtenslip],
        ten_length: &[MjtNum; "tendon lengths"; model.ffi().ntendon],
        (mut = unsafe) wrap_obj: &[[i32; 2] [force]; "geom id; -1: site; -2: pulley"; model.ffi().nwrap],
        wrap_xpos: &[[MjtNum; 6] [force]; "Cartesian 3D points in all paths"; model.ffi().nwrap],
        cap_beta: &[MjtNum; "capstan exponent mu*theta per frictional bend"; model.ffi().ncap],
        cap_weight: &[MjtNum; "cumulative tail weight per frictional bend"; model.ffi().ncap],
        actuator_length: &[MjtNum; "actuator lengths, one per force output"; model.ffi().nout],
        (mut = unsafe) moment_rownnz: &[i32; "number of non-zeros in actuator_moment row"; model.ffi().nout],
        (mut = unsafe) moment_rowadr: &[i32; "row start address in colind array"; model.ffi().nout],
        (mut = unsafe) moment_colind: &[i32; "column indices in sparse Jacobian"; model.ffi().nJmom],
        actuator_moment: &[MjtNum; "actuator moments"; model.ffi().nJmom],
        crb: &[[MjtNum; 10] [force]; "com-based composite inertia and mass"; model.ffi().nbody],
        M: &[MjtNum; "inertia (sparse)"; model.ffi().nC],
        qLD: &[MjtNum; "L'*D*L factorization of M (sparse)"; model.ffi().nC],
        qLDiagInv: &[MjtNum; "1/diag(D)"; model.ffi().nv],
        bvh_active: &[MjtBool; "was bounding volume checked for collision"; model.ffi().nbvh],
        tree_awake: &[i32; "is tree awake; 0: asleep; 1: awake"; model.ffi().ntree],
        body_awake: &[MjtSleepState [force]; "body sleep state"; model.ffi().nbody],
        (mut = unsafe) body_awake_ind: &[i32; "indices of awake and static bodies"; model.ffi().nbody],
        (mut = unsafe) parent_awake_ind: &[i32; "indices of bodies with awake or static parents"; model.ffi().nbody],
        (mut = unsafe) dof_awake_ind: &[i32; "indices of awake dofs"; model.ffi().nv],
        flexedge_velocity: &[MjtNum; "flex edge velocities"; model.ffi().nflexedge],
        ten_velocity: &[MjtNum; "tendon velocities"; model.ffi().ntendon],
        actuator_velocity: &[MjtNum; "actuator velocities, one per force output"; model.ffi().nout],
        cvel: &[[MjtNum; 6] [force]; "com-based velocity (rot:lin)"; model.ffi().nbody],
        cdof_dot: &[[MjtNum; 6] [force]; "time-derivative of cdof (rot:lin)"; model.ffi().nv],
        qfrc_bias: &[MjtNum; "C(qpos,qvel)"; model.ffi().nv],
        qfrc_spring: &[MjtNum; "passive spring force"; model.ffi().nv],
        qfrc_damper: &[MjtNum; "passive damper force"; model.ffi().nv],
        qfrc_gravcomp: &[MjtNum; "passive gravity compensation force"; model.ffi().nv],
        qfrc_fluid: &[MjtNum; "passive fluid force"; model.ffi().nv],
        qfrc_adhesion: &[MjtNum; "passive contact adhesion force"; model.ffi().nv],
        qfrc_passive: &[MjtNum; "total passive force"; model.ffi().nv],
        subtree_linvel: &[[MjtNum; 3] [force]; "linear velocity of subtree com"; model.ffi().nbody],
        subtree_angmom: &[[MjtNum; 3] [force]; "angular momentum about subtree com"; model.ffi().nbody],
        qH: &[MjtNum; "L'*D*L factorization of modified M"; model.ffi().nC],
        qHDiagInv: &[MjtNum; "1/diag(D) of modified M"; model.ffi().nv],
        qDeriv: &[MjtNum; "d (passive + actuator - bias) / d qvel"; model.ffi().nD],
        qLU: &[MjtNum; "sparse LU of (M - dt*qDeriv)"; model.ffi().nD],
        actuator_force: &[MjtNum; "actuator force in actuation space"; model.ffi().nout],
        qfrc_actuator: &[MjtNum; "actuator force in joint space"; model.ffi().nv],
        qfrc_smooth: &[MjtNum; "net unconstrained force"; model.ffi().nv],
        qacc_smooth: &[MjtNum; "unconstrained acceleration"; model.ffi().nv],
        ten_tref: &[MjtNum; "tendon reference tension for capstan friction"; model.ffi().ntendon],
        qfrc_constraint: &[MjtNum; "constraint force (flag ipc: incl. flex contact)"; model.ffi().nv],
        qfrc_inverse: &[MjtNum; "net external force; should equal qfrc_applied + J'*xfrc_applied + qfrc_actuator"; model.ffi().nv],
        cacc: &[[MjtNum; 6] [force]; "com-based acceleration"; model.ffi().nbody],
        cfrc_int: &[[MjtNum; 6] [force]; "com-based interaction force with parent"; model.ffi().nbody],
        cfrc_ext: &[[MjtNum; 6] [force]; "com-based external force on body"; model.ffi().nbody],
        (mut = unsafe) contact: &[MjContact; "array of all detected contacts"; ffi().ncon],
        (mut = unsafe) efc_type: &[MjtConstraint [force]; "constraint type"; ffi().nefc],
        (mut = unsafe) efc_id: &[i32; "id of object of specified type"; ffi().nefc],
        (read = unsafe) efc_J_rownnz: &[i32; "number of non-zeros in constraint Jacobian row"; ffi().nefc],
        (read = unsafe) efc_J_rowadr: &[i32; "row start address in colind array"; ffi().nefc],
        (read = unsafe) efc_J_rowsuper: &[i32; "number of subsequent rows in supernode"; ffi().nefc],
        (read = unsafe) efc_J_colind: &[i32; "column indices in constraint Jacobian"; ffi().nJ],
        efc_J: &[MjtNum; "constraint Jacobian"; efc_j_len()],
        efc_pos: &[MjtNum; "constraint position (equality, limit, contact)"; ffi().nefc],
        efc_margin: &[MjtNum; "inclusion margin (limit, contact)"; ffi().nefc],
        efc_frictionloss: &[MjtNum; "frictionloss (friction)"; ffi().nefc],
        (read = unsafe) efc_diagA: &[MjtNum; "diagonal of A matrix, approximate or exact"; ffi().nefc],
        (read = unsafe) efc_KBIP: &[[MjtNum; 4] [force]; "stiffness, damping, impedance, imp'"; ffi().nefc],
        (read = unsafe) efc_D: &[MjtNum; "constraint mass"; ffi().nefc],
        (read = unsafe) efc_R: &[MjtNum; "inverse constraint mass"; ffi().nefc],
        (mut = unsafe) tendon_efcadr: &[i32; "first efc address involving tendon; -1: none"; model.ffi().ntendon],
        (mut = unsafe) tree_island: &[i32; "island id of this tree; -1: none"; model.ffi().ntree],
        (mut = unsafe) island_ntree: &[i32; "number of trees in this island"; ffi().nisland],
        (mut = unsafe) island_itreeadr: &[i32; "island start address in itree vector"; ffi().nisland],
        (mut = unsafe) map_itree2tree: &[i32; "map from itree to tree"; model.ffi().ntree],
        (mut = unsafe) dof_island: &[i32; "island id of this dof; -1: none"; model.ffi().nv],
        (mut = unsafe) island_nv: &[i32; "number of dofs in this island"; ffi().nisland],
        (mut = unsafe) island_idofadr: &[i32; "island start address in idof vector"; ffi().nisland],
        (mut = unsafe) island_dofadr: &[i32; "island start address in dof vector"; ffi().nisland],
        (mut = unsafe) map_dof2idof: &[i32; "map from dof to idof"; model.ffi().nv],
        (mut = unsafe) map_idof2dof: &[i32; "map from idof to dof;  >= nidof: unconstrained"; model.ffi().nv],
        (read = unsafe) ifrc_smooth: &[MjtNum; "net unconstrained force"; ffi().nidof],
        (read = unsafe) iacc_smooth: &[MjtNum; "unconstrained acceleration"; ffi().nidof],
        (read = unsafe) iacc: &[MjtNum; "acceleration"; ffi().nidof],
        (mut = unsafe) efc_island: &[i32; "island id of this constraint"; ffi().nefc],
        (mut = unsafe) island_ne: &[i32; "number of equality constraints in island"; ffi().nisland],
        (mut = unsafe) island_nf: &[i32; "number of friction constraints in island"; ffi().nisland],
        (mut = unsafe) island_nefc: &[i32; "number of constraints in island"; ffi().nisland],
        (mut = unsafe) island_iefcadr: &[i32; "start address in iefc vector"; ffi().nisland],
        (mut = unsafe) map_efc2iefc: &[i32; "map from efc to iefc"; ffi().nefc],
        (mut = unsafe) map_iefc2efc: &[i32; "map from iefc to efc"; ffi().nefc],
        (mut = unsafe) iefc_type: &[MjtConstraint [force]; "constraint type"; ffi().nefc],
        (mut = unsafe) iefc_id: &[i32; "id of object of specified type"; ffi().nefc],
        iefc_frictionloss: &[MjtNum; "frictionloss (friction)"; ffi().nefc],
        (read = unsafe) iefc_D: &[MjtNum; "constraint mass"; ffi().nefc],
        (read = unsafe) iefc_R: &[MjtNum; "inverse constraint mass"; ffi().nefc],
        (mut = unsafe) efc_Y_rownnz: &[i32; "number of non-zeros in Y row"; ffi().nefc],
        (mut = unsafe) efc_Y_rowadr: &[i32; "row start address in Y colind array"; ffi().nefc],
        (mut = unsafe) efc_Y_colind: &[i32; "column indices in sparse Y"; ffi().nY],
        (read = unsafe) efc_Y: &[MjtNum; "whitened Jacobian Y = J*M^(-1/2)"; ffi().nY],
        (mut = unsafe) efc_AR_rownnz: &[i32; "number of non-zeros in AR"; ffi().nefc],
        (mut = unsafe) efc_AR_rowadr: &[i32; "row start address in AR colind array"; ffi().nefc],
        (mut = unsafe) efc_AR_colind: &[i32; "column indices in sparse AR"; ffi().nA],
        (read = unsafe) efc_AR: &[MjtNum; "J*inv(M)*J' + R"; ffi().nA],
        (read = unsafe) efc_vel: &[MjtNum; "velocity in constraint space: J*qvel"; ffi().nefc],
        (read = unsafe) efc_aref: &[MjtNum; "reference pseudo-acceleration"; ffi().nefc],
        (read = unsafe) efm_c: &[MjtNum; "smooth-force shift h*K*qvel"; model.ffi().nv],
        (read = unsafe) efm_diag: &[MjtNum; "effective-metric diagonal h*D + h^2*K"; model.ffi().nv],
        efm_ck: &[MjtNum; "diagonal stiffness h*k, for the smooth shift"; model.ffi().nv],
        (read = unsafe) efm_sdiag: &[MjtNum; "diagonal additions to M in the backbone"; model.ffi().nv],
        (read = unsafe) efm_fluid: &[MjtNum; "fluid drag blocks in M's sparsity pattern"; model.ffi().nC],
        (mut = unsafe) efm_tid: &[i32; "ids of tendons with terms in the metric"; ffi().nefmT],
        (read = unsafe) efm_ts: &[MjtNum; "tendon metric scale h^2*k + h*b, tid indexed"; ffi().nefmT],
        (read = unsafe) efm_tk: &[MjtNum; "tendon stiffness h*k for shift, tid indexed"; ffi().nefmT],
        (mut = unsafe) efm_aid: &[i32; "ids of actuators with terms in the metric"; ffi().nefmA],
        efm_as: &[MjtNum; "actuator metric scale h^2*gp + h*gv, aid indexed"; ffi().nefmA],
        efm_ak: &[MjtNum; "actuator stiffness h*gp, aid indexed"; ffi().nefmA],
        efm_ca: &[MjtNum; "actuation-stage smooth-force shift"; model.ffi().nv],
        (mut = unsafe) efm_K_rownnz: &[i32; "effective-stiffness CSR row nonzeros"; model.ffi().nv],
        (mut = unsafe) efm_K_rowadr: &[i32; "effective-stiffness CSR row addresses"; model.ffi().nv],
        (mut = unsafe) efm_K_colind: &[i32; "effective-stiffness CSR column indices"; ffi().nefmK],
        efm_K_val: &[MjtNum; "effective-stiffness CSR values"; ffi().nefmK],
        (mut = unsafe) efm_dofid: &[i32; "block k -> dof address of its vertex triple"; ffi().nefmdof],
        (mut = unsafe) efm_con_ind: &[i32; "contact rows, packed [nnz, conid, colind...]"; ffi().nefmcon],
        efm_con_val: &[MjtNum; "contact rows, packed [scale, force, val...]"; ffi().nefmcon],
        (read = unsafe) efm_conK: &[MjtNum; "packed aggregated contact lower-triangle CSR"; ffi().nefmconK],
        (read = unsafe) efm_L: &[MjtNum; "packed Cholesky factor of M+K or island lists"; ffi().nefmL],
        (read = unsafe) efc_b: &[MjtNum; "linear cost term: J*qacc_smooth - aref"; ffi().nefc],
        (read = unsafe) iefc_aref: &[MjtNum; "reference pseudo-acceleration"; ffi().nefc],
        (read = unsafe) iefc_state: &[MjtConstraintState [force]; "constraint state"; ffi().nefc],
        (read = unsafe) iefc_force: &[MjtNum; "constraint force in constraint space"; ffi().nefc],
        (read = unsafe) efc_state: &[MjtConstraintState [force]; "constraint state"; ffi().nefc],
        (read = unsafe) efc_force: &[MjtNum; "constraint force in constraint space"; ffi().nefc],
        (read = unsafe) ifrc_constraint: &[MjtNum; "constraint force"; ffi().nidof]
    }
}

impl<M: ModelType> Drop for MjData<M> {
    fn drop(&mut self) {
        // SAFETY: self.data is a valid non-null mjData pointer; called exactly once in Drop.
        unsafe {
            mj_deleteData(self.data.as_ptr());
        }
    }
}

impl<M: ModelType + Clone> Clone for MjData<M> {
    /// # Note
    /// MuJoCo aborts the process through `mjERROR` when an allocation fails, so this never fails.
    #[expect(deprecated, reason = "try_clone keeps the implementation until it is removed")]
    fn clone(&self) -> Self {
        self.try_clone().expect("not enough space to clone data")
    }
}

impl<M: ModelType + Clone> MjData<M> {
    /// Fallible version of [`Clone::clone`].
    ///
    /// # Note
    /// MuJoCo ends the process when the allocation fails, so this never returns `Err`.
    ///
    /// # Errors
    /// Returns [`MjDataError::AllocationFailed`] if MuJoCo fails to allocate
    /// the copy.
    #[deprecated(
        since = "6.0.0",
        note = "always returns Ok; use `clone`"
    )]
    pub fn try_clone(&self) -> Result<Self, MjDataError> {
        let raw = unsafe { mj_copyData(ptr::null_mut(), self.model.ffi(), self.ffi()) };
        NonNull::new(raw)
            .map(|data| Self { data, model: self.model.clone() })
            .ok_or(MjDataError::AllocationFailed)
    }
}

info_with_view!(Data, actuator,
    [ctrl: MjtNum,
     [actuator_] length: MjtNum,
     [actuator_] velocity: MjtNum,
     [actuator_] force: MjtNum],
    [],
    [act: MjtNum], M: ModelType);

info_with_view!(Data, body,
    [xfrc_applied: MjtNum,
     xpos: MjtNum,
     xquat: MjtNum,
     xmat: MjtNum,
     xipos: MjtNum,
     xiquat: MjtNum,
     ximat: MjtNum,
     subtree_com: MjtNum,
     cinert: MjtNum,
     crb: MjtNum,
     cvel: MjtNum,
     subtree_linvel: MjtNum,
     subtree_angmom: MjtNum,
     cacc: MjtNum,
     cfrc_int: MjtNum,
     cfrc_ext: MjtNum,
     [body_] awake: MjtSleepState [force]],
    [],
    [], M: ModelType);

info_with_view!(Data, camera,
    [[cam_] xpos: MjtNum,
     [cam_] xmat: MjtNum],
    [],
    [], M: ModelType);

info_with_view!(Data, geom,
    [[geom_] xpos: MjtNum,
     [geom_] xquat: MjtNum,
     [geom_] xmat: MjtNum],
    [],
    [], M: ModelType);

info_with_view!(Data, joint,
    [qpos: MjtNum,
     qvel: MjtNum,
     qacc_warmstart: MjtNum,
     qfrc_applied: MjtNum,
     qacc: MjtNum,
     xanchor: MjtNum,
     xaxis: MjtNum,
     qLDiagInv: MjtNum,
     qfrc_bias: MjtNum,
     qfrc_spring: MjtNum,
     qfrc_damper: MjtNum,
     qfrc_gravcomp: MjtNum,
     qfrc_fluid: MjtNum,
     qfrc_adhesion: MjtNum,
     qfrc_passive: MjtNum,
     qfrc_actuator: MjtNum,
     qfrc_smooth: MjtNum,
     qacc_smooth: MjtNum,
     qfrc_constraint: MjtNum,
     qfrc_inverse: MjtNum],
    [],
    [plastic: MjtNum], M: ModelType);

info_with_view!(Data, light,
    [[light_] xpos: MjtNum,
     [light_] xdir: MjtNum],
    [],
    [], M: ModelType);

info_with_view!(Data, sensor,
    [[sensor] data: MjtNum],
    [],
    [], M: ModelType);

info_with_view!(Data, site,
    [[site_] xpos: MjtNum,
     [site_] xquat: MjtNum,
     [site_] xmat: MjtNum],
    [],
    [], M: ModelType);

info_with_view!(Data, tendon,
    [[ten_] J: MjtNum,
     [ten_] length: MjtNum,
     [ten_] velocity: MjtNum,
     [ten_] tref: MjtNum],
    [[ten_] wrapadr: i32,
     [ten_] wrapnum: i32,
     [tendon_] efcadr: i32],
    [[ten_] Jslip: MjtNum,
     cap_beta: MjtNum,
     cap_weight: MjtNum,
     plastic: MjtNum], M: ModelType);

/**************************************************************************************************/
// Unit tests
/**************************************************************************************************/

#[cfg(test)]
// The loop indices are needed for FFI pointer arithmetic (e.g. `ptr.add(i * stride + j)`).
#[allow(clippy::needless_range_loop)]
mod test {
    use crate::assert_relative_eq;
    use crate::prelude::*;
    use super::*;

    const MODEL: &str = "
<mujoco>
  <asset>
    <mesh name=\"cube\" vertex=\"-0.5 -0.5 -0.5  0.5 -0.5 -0.5  -0.5  0.5 -0.5  0.5  0.5 -0.5  -0.5 -0.5  0.5  0.5 -0.5  0.5  -0.5  0.5  0.5  0.5  0.5  0.5\"/>
    <hfield name=\"terrain\" nrow=\"10\" ncol=\"10\" size=\"10 10 .1 .1\"/>
  </asset>
  <worldbody>
    <light ambient=\"0.2 0.2 0.2\"/>
    <body name=\"ball\" pos=\".2 .2 .1\">
        <geom name=\"green_sphere\" size=\".1\" rgba=\"0 1 0 1\" solref=\"0.004 1.0\"/>
        <joint name=\"ball\" type=\"free\"/>
    </body>

    <body name=\"ball2\" pos=\".7 .2 .1\">
        <geom name=\"green_sphere2\" size=\".1\" rgba=\"0 1 0 1\" solref=\"0.004 1.0\"/>
        <joint name=\"ball2\" type=\"free\"/>
    </body>

    <geom name=\"floor1\" type=\"plane\" size=\"10 10 1\" solref=\"0.004 1.0\"/>
    <geom name=\"mesh_cube\" type=\"mesh\" mesh=\"cube\" pos=\"2 2 0.5\"/>
    <geom name=\"hfield_terrain\" type=\"hfield\" hfield=\"terrain\" pos=\"-2 -2 0\"/>
  </worldbody>
  <actuator>
    <motor name=\"motor_ball\" joint=\"ball\"/>
  </actuator>
</mujoco>";


    #[test]
    fn test_joint_view() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();
        let joint_info = data.joint("ball").unwrap();
        let body_info = data.body("ball").unwrap();

        for _ in 0..10 {
            data.step();
        }

        /* The ball should start in a still position */
        let mut joint_view = joint_info.view(&data);
        assert_relative_eq!(joint_view.qvel[0], 0.0, epsilon=1e-9);  // vx
        assert_relative_eq!(joint_view.qvel[1], 0.0, epsilon=1e-9);  // vy
        // assert_relative_eq!(view.qvel[2], 0.0);  // vz Ignore due to slight instability of the model.
        assert_relative_eq!(joint_view.qvel[3], 0.0, epsilon=1e-9);  // wx
        assert_relative_eq!(joint_view.qvel[4], 0.0, epsilon=1e-9);  // wy
        assert_relative_eq!(joint_view.qvel[5], 0.0, epsilon=1e-9);  // wz

        /* Give the ball some velocity */
        let mut joint_view_mut = joint_info.view_mut(&mut data);
        joint_view_mut.qvel[0] = 0.5;  // vx = 0.5 m/s
        joint_view_mut.qvel[4] = 0.5 / 0.1;  // wy = 0.5 m/s / 0.1 m

        let initial_qpos: [MjtNum; 3] = joint_view_mut.qpos[..3].try_into().unwrap();  // initial x, y and z.
        data.step();

        /* Test if the ball is moving in the x direction and rotating around y. */
        joint_view = joint_info.view(&data);
        assert_eq!(joint_view.qfrc_spring.len(), joint_view.qvel.len());
        assert_eq!(joint_view.qfrc_damper.len(), joint_view.qvel.len());
        assert_eq!(joint_view.qfrc_gravcomp.len(), joint_view.qvel.len());
        assert_eq!(joint_view.qfrc_fluid.len(), joint_view.qvel.len());
        joint_view = joint_info.view(&data);
        assert_relative_eq!(joint_view.qvel[0], 0.5, epsilon=1e-3);  // vx
        assert_relative_eq!(joint_view.qvel[4], 0.5 / 0.1, epsilon=1e-3);  // wy

        /* Test correct placement */
        let timestep = model.opt().timestep;
        assert_relative_eq!(joint_view.qpos[0], initial_qpos[0] + timestep * joint_view.qvel[0], epsilon=1e-9);  // p = p + dp/dt * dt
        assert_relative_eq!(joint_view.qpos[1], initial_qpos[1] + timestep * joint_view.qvel[1], epsilon=1e-9);
        assert_relative_eq!(joint_view.qpos[2], initial_qpos[2] + timestep * joint_view.qvel[2], epsilon=1e-9);

        /* Test consistency with the body */
        data.step1();  // update derived variables.

        joint_view = joint_info.view(&data);
        let body_view = body_info.view(&data);
        /* Consistency in position */
        assert_relative_eq!(joint_view.qpos[0], body_view.xpos[0], epsilon=1e-9);  // same position.
        assert_relative_eq!(joint_view.qpos[1], body_view.xpos[1], epsilon=1e-9);
        assert_relative_eq!(joint_view.qpos[2], body_view.xpos[2], epsilon=1e-9);

        assert_relative_eq!(joint_view.qpos[3], body_view.xquat[0], epsilon=1e-9);  // same orientation.
        assert_relative_eq!(joint_view.qpos[4], body_view.xquat[1], epsilon=1e-9);
        assert_relative_eq!(joint_view.qpos[5], body_view.xquat[2], epsilon=1e-9);
        assert_relative_eq!(joint_view.qpos[6], body_view.xquat[3], epsilon=1e-9);

        /* Consistency in velocity */
        assert_relative_eq!(joint_view.qvel[0], body_view.cvel[3], epsilon=1e-9);  // same position velocity.
        assert_relative_eq!(joint_view.qvel[1], body_view.cvel[4], epsilon=1e-9);
        assert_relative_eq!(joint_view.qvel[2], body_view.cvel[5], epsilon=1e-9);

        assert_relative_eq!(joint_view.qvel[3], body_view.cvel[0], epsilon=1e-9);  // same rotational velocity.
        assert_relative_eq!(joint_view.qvel[4], body_view.cvel[1], epsilon=1e-9);
        assert_relative_eq!(joint_view.qvel[5], body_view.cvel[2], epsilon=1e-9);
    }

    #[test]
    fn test_actuator_view() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let data = model.make_data();
        let actuator_info = data.actuator("motor_ball").unwrap();

        let actuator_view = actuator_info.view(&data);
        assert_eq!(actuator_view.length.len(), 1);
        assert_eq!(actuator_view.velocity.len(), 1);
        assert_eq!(actuator_view.force.len(), 1);
        assert!(actuator_view.act.is_none());

        // Test if indexing corresponds to exact data structure mapping
        let outadr = model.actuator_outadr()[actuator_info.id] as usize;
        unsafe {
            assert_relative_eq!(actuator_view.length[0], *data.ffi().actuator_length.add(outadr), epsilon=1e-9);
            assert_relative_eq!(actuator_view.velocity[0], *data.ffi().actuator_velocity.add(outadr), epsilon=1e-9);
            assert_relative_eq!(actuator_view.force[0], *data.ffi().actuator_force.add(outadr), epsilon=1e-9);
        }
    }

    #[test]
    fn test_body_view() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();
        let body_info = data.body("ball2").unwrap();
        let mut cvel;

        data.step1();

        for _ in 0..10 {
            data.step2();
            data.step1();  // step() and step2() update before integration, thus we need to manually update non-state variables.
        }

        // The ball should start in a still position.
        // Use a loose epsilon because physics simulation results can differ by small
        // floating-point amounts across architectures (e.g. x86_64 vs aarch64).
        cvel = body_info.view(&data).cvel;
        assert_relative_eq!(cvel[0], 0.0, epsilon=1e-5);
        assert_relative_eq!(cvel[1], 0.0, epsilon=1e-5);
        assert_relative_eq!(cvel[2], 0.0, epsilon=1e-5);
        assert_relative_eq!(cvel[3], 0.0, epsilon=1e-5);
        assert_relative_eq!(cvel[4], 0.0, epsilon=1e-5);
        // assert_relative_eq!(cvel[5], 0.0);  // Ignore due to slight instability of the model.

        // Give the ball some velocity
        body_info.view_mut(&mut data).xfrc_applied[0] = 5.0;
        data.step2();
        data.step1();

        let view = body_info.view(&data);
        cvel = view.cvel;
        println!("{:?}", cvel);
        assert_relative_eq!(cvel[0], 0.0, epsilon=1e-9);
        assert!(cvel[1] > 0.0);  // wy should be positive when rolling with positive vx.
        assert_relative_eq!(cvel[2], 0.0, epsilon=1e-9);
        assert!(cvel[3] > 0.0);  // vx should point in the direction of the applied force.
        // assert_relative_eq!(cvel[5], 0.0);  // vz should be 0, but we don't test it due to jumpiness (instability) of the ball.

        assert_relative_eq!(view.xfrc_applied[0], 5.0, epsilon=1e-9); // the original force should stay applied.

        data.step2();
        data.step1();
    }

    #[test]
    fn test_copy_reset_variants() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        // Test reset variants
        data.reset();
        // SAFETY: no accessor with a validity invariant (bvh_active, body_awake)
        // is called before the data is dropped.
        unsafe { data.reset_debug(7) };
        // MODEL has no keyframes so use reset_keyframe and check OOB behaviour.
        assert!(data.reset_keyframe(0).is_err());
    }

    #[test]
    fn test_dynamics_and_sensors() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        // Simulation pipeline components
        data.fwd_position();
        data.fwd_velocity();
        data.fwd_actuation();
        data.fwd_acceleration();
        data.fwd_constraint();

        data.euler();
        data.runge_kutta(4);
        // data.implicit();  // integrator isn't implicit in the model => skip this check

        data.inv_position();
        data.inv_velocity();
        data.inv_constraint();
        data.compare_fwd_inv();

        // Sensors
        data.sensor_pos();
        data.sensor_vel();
        data.sensor_acc();

        data.energy_pos();
        data.energy_vel();

        data.check_pos();
        data.check_vel();
        data.check_acc();

        data.kinematics();
        data.com_pos();
        data.camlight();
        data.flex_comp();
        data.tendon_comp();
        data.transmission();
        data.crb_comp();
        data.make_m();
        data.factor_m();
        data.com_vel();
        data.passive();
        data.subtree_vel();
    }


    #[test]
    fn test_rne_and_collision_pipeline() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();
        for _ in 0..5 {
            data.step();
        }

        // mj_rne writes an nv-element vector, which the wrapper returns as a Vec
        data.rne(true);

        data.rne_post_constraint();

        // Collision and constraint pipeline
        data.collision();
        data.make_constraint();
        data.island();
        data.project_constraint();
        data.reference_constraint();

        let nefc = data.nefc() as usize;
        assert!(nefc > 0, "expected at least one effective constraint after stepping");
        let jar = vec![0.0; nefc];
        let mut cost = 0.0;
        data.constraint_update(&jar, None).unwrap();
        data.constraint_update(&jar, Some(&mut cost)).unwrap();
    }

    #[test]
    fn test_add_contact() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        // Add a dummy contact. `add_contact` is `unsafe`: the caller guarantees the contact is
        // valid for the model (a fully-zeroed contact is in range here).
        let dummy_contact: MjContact = bytemuck::Zeroable::zeroed();
        unsafe { data.add_contact(&dummy_contact).unwrap(); }
        assert_eq!(data.ncon(), 1, "contact count should reflect the added contact");
    }

    #[test]
    fn test_jacobian() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        let nv = data.model.ffi().nv as usize;
        let expected_len = 3 * nv;

        // Use a small offset point relative to the joint origin
        let point = [0.1, 0.0, 0.0];

        let ball_body_id = model.body("ball").unwrap().id;

        // Test global point Jacobian
        let (jacp, jacr) = data.jac(true, true, &point, ball_body_id);
        assert_eq!(jacp.len(), expected_len);
        assert_eq!(jacr.len(), expected_len);

        // Test body frame Jacobian
        let (jacp_body, jacr_body) = data.jac_body(true, true, ball_body_id);
        assert_eq!(jacp_body.len(), expected_len);
        assert_eq!(jacr_body.len(), expected_len);

        // Test body COM Jacobian
        let (jacp_com, jacr_com) = data.jac_body_com(true, true, ball_body_id);
        assert_eq!(jacp_com.len(), expected_len);
        assert_eq!(jacr_com.len(), expected_len);

        // Test subtree COM Jacobian (translational only)
        let jac_subtree = data.jac_subtree_com(0);
        assert_eq!(jac_subtree.len(), expected_len);

        // Test geom Jacobian
        let green_geom_id = model.geom("green_sphere").unwrap().id;
        let (jacp_geom, jacr_geom) = data.jac_geom(true, true, green_geom_id);
        assert_eq!(jacp_geom.len(), expected_len);
        assert_eq!(jacr_geom.len(), expected_len);

        // Test site Jacobian - only if sites exist
        if model.ffi().nsite > 0 {
            let site_id = 0usize;
            let (jacp_site, jacr_site) = data.jac_site(true, true, site_id);
            assert_eq!(jacp_site.len(), expected_len);
            assert_eq!(jacr_site.len(), expected_len);
        }

        // Test flags set to false produce empty Vec
        let (jacp_none, jacr_none) = data.jac(false, false, &[0.0; 3], ball_body_id);
        assert!(jacp_none.is_empty());
        assert!(jacr_none.is_empty());
    }

    #[test]
    fn test_angmom_and_object_dynamics() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        let mat = data.angmom_mat(0);
        assert_eq!(mat.len(), (3 * data.model.ffi().nv as usize));

        let vel = data.object_velocity(MjtObjBase::mjOBJ_BODY, 0, true);
        assert_eq!(vel.len(), 6);

        let acc = data.object_acceleration(MjtObjBase::mjOBJ_BODY, 0, false);
        assert_eq!(acc.len(), 6);
    }

    #[test]
    fn test_jac_subtree_com_and_angmom_mat_into() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();
        let required = 3 * data.model.ffi().nv as usize;

        let mut jacp = vec![MjtNum::NAN; required + 2];
        data.jac_subtree_com_into(1, &mut jacp);
        assert!(jacp[..required].iter().all(|v| v.is_finite()));
        assert!(jacp[required..].iter().all(|v| v.is_nan()), "elements above 3 * nv keep their previous values");

        let mut mat = vec![MjtNum::NAN; required + 2];
        data.angmom_mat_into(1, &mut mat);
        assert!(mat[..required].iter().all(|v| v.is_finite()));
        assert!(mat[required..].iter().all(|v| v.is_nan()), "elements above 3 * nv keep their previous values");

        assert!(matches!(
            data.try_jac_subtree_com_into(1, &mut vec![0 as MjtNum; required - 1]),
            Err(MjDataError::BufferTooSmall { name: "jacp", .. })
        ));
        assert!(matches!(
            data.try_angmom_mat_into(1, &mut vec![0 as MjtNum; required - 1]),
            Err(MjDataError::BufferTooSmall { name: "mat", .. })
        ));
    }

    #[test]
    fn test_geom_distance_and_transforms() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();
        data.step();

        // Test actual distance between two different geoms (green_sphere and green_sphere2).
        // green_sphere is at (.2, .2, .1) and green_sphere2 is at (.7, .2, .1), both with radius 0.1.
        // Expected distance ~= 0.5 - 2*0.1 = 0.3 (center distance minus both radii).
        let geom0_id = model.name_to_id(MjtObjBase::mjOBJ_GEOM, "green_sphere").unwrap();
        let geom1_id = model.name_to_id(MjtObjBase::mjOBJ_GEOM, "green_sphere2").unwrap();

        let mut ft = [0.0; 6];
        let dist = data.geom_distance(geom0_id, geom1_id, 1.0, Some(&mut ft));
        assert!(dist > 0.0, "distance between separate geoms should be positive, got {dist}");
        assert!(dist < 1.0, "distance should be less than distmax, got {dist}");
        assert_relative_eq!(dist, 0.3, epsilon=1e-3);
        // fromto should be populated: first 3 = nearest point on geom0, last 3 = nearest point on geom1
        let ft_norm = ft.iter().map(|x| x * x).sum::<MjtNum>().sqrt();
        assert!(ft_norm > 0.0, "fromto should be non-zero for non-overlapping geoms");

        let pos = [0.0; 3];
        let quat = [1.0, 0.0, 0.0, 0.0];
        let (xpos, xmat) = data.local_to_global(&pos, &quat, 0, MjtSameFrame::mjSAMEFRAME_NONE);
        assert_eq!(xpos.len(), 3);
        assert_eq!(xmat.len(), 9);

        let ray_vecs = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]];
        let rays = data.multi_ray(&pos, &ray_vecs, None, false, None, 10.0, None);
        assert_eq!(rays.0.len(), 3);
        assert_eq!(rays.1.len(), 3);

        let (_geomid, dist) = data.ray(&pos, &[1.0, 0.0, 0.0], None, true, None, None);
        assert!(dist.is_finite());

        // ray API with normal output (optional parameter)
        let mut normal = [0.0; 3];
        let (_geomid2, dist2) = data.ray(&pos, &[1.0, 0.0, 0.0], None, true, None, Some(&mut normal));
        assert!(dist2.is_finite());
        let norm_len = (normal[0]*normal[0] + normal[1]*normal[1] + normal[2]*normal[2]).sqrt();
        if dist2 >= 0.0 {
            // hit - normal should be non-zero
            assert!(norm_len > 0.0);
        } else {
            // no hit - normal buffer is unchanged / zeroed
            assert_eq!(normal, [0.0; 3]);
        }

        let mut normals_buf = vec![[0.0; 3]; ray_vecs.len()];
        let (gids, dists) = data.multi_ray(&pos, &ray_vecs, None, false, None, 10.0, Some(&mut normals_buf));
        assert_eq!(gids.len(), normals_buf.len());
        assert_eq!(dists.len(), normals_buf.len());
        for (d, n) in dists.iter().zip(normals_buf.iter()) {
            let l = (n[0]*n[0] + n[1]*n[1] + n[2]*n[2]).sqrt();
            if *d >= 0.0 {
                assert!(l > 0.0);
            } else {
                assert_eq!(*n, [0.0; 3]);
            }
        }
    }

    #[test]
    fn test_constraint_update_checks_jar_length() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        // Need to step to generate contact constraints
        // Multiple steps ensure collisions are properly detected and compiled
        for _ in 0..5 {
            data.step();
        }

        // After stepping with a contact-rich model, nefc should be > 0
        let nefc = data.ffi().nefc as usize;
        assert!(nefc > 0, "Expected nefc > 0 after stepping with contact model, got {}", nefc);

        // correct length should not panic
        let jar = vec![0.0; nefc];
        data.constraint_update(&jar, None).unwrap();

        // wrong length should return Err
        let bad_jar = vec![0.0; 1];
        let result = data.constraint_update(&bad_jar, None);
        assert!(result.is_err());
    }

    #[test]
    fn test_init_history_ctrl_and_sensor() {
        const HIST_MODEL: &str = r#"
<mujoco>
  <option timestep="0.015625"/>
  <worldbody>
    <body name="body">
      <joint name="slide" type="slide"/>
      <geom size="0.1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="motor0" joint="slide" delay="0.0625" nsample="6"/>
  </actuator>
  <sensor>
    <jointpos name="jointpos0" joint="slide" delay="0.03125" interp="linear" nsample="4"/>
  </sensor>
</mujoco>
"#;

        let model = MjModel::from_xml_string(HIST_MODEL).unwrap();
        let mut data = model.make_data();

        // mj_readCtrl and mj_readSensor read at (time - delay). Times are binary-exact, because C
        // interpolates a time that rounds to just above a sample instead of matching it.
        let timestep = model.opt().timestep;
        let delay_ctrl = model.actuator_delay()[0];
        let times_ctrl: Vec<MjtNum> = (0..model.actuator_history()[0][0]).map(|i| MjtNum::from(i) * timestep).collect();
        let values_ctrl = vec![10.0, 20.0, 30.0, 40.0, 50.0, 60.0];
        data.init_ctrl_history(0, Some(&times_ctrl), &values_ctrl).unwrap();

        // exact match -> Cow::Borrowed
        let Cow::Borrowed(&[val]) = data.read_ctrl(0, times_ctrl[2] + delay_ctrl, 1) else {
            panic!("exact match should yield Cow::Borrowed with one control");
        };
        assert_relative_eq!(val, 30.0, epsilon=1e-12);

        // ZOH between samples -> Cow::Borrowed of the older sample
        let mid_ctrl = (times_ctrl[1] + times_ctrl[2]) / 2.0 + delay_ctrl;
        let Cow::Borrowed(&[val]) = data.read_ctrl(0, mid_ctrl, 0) else {
            panic!("ZOH should yield Cow::Borrowed with one control");
        };
        assert_relative_eq!(val, 20.0, epsilon=1e-12);

        // linear interpolation -> Cow::Owned
        let Cow::Owned(interpolated) = data.read_ctrl(0, mid_ctrl, 1) else {
            panic!("interpolation should yield Cow::Owned");
        };
        assert_eq!(interpolated.len(), 1);
        assert_relative_eq!(interpolated[0], 25.0, epsilon=1e-9);

        // the variants agree with read_ctrl on both paths
        for (time, expected) in [(times_ctrl[2] + delay_ctrl, 30.0), (mid_ctrl, 25.0)] {
            assert_relative_eq!(data.read_ctrl_fixed::<1>(0, time, 1)[0], expected, epsilon=1e-9);
            let mut dst = [0.0];
            data.read_ctrl_into(0, time, 1, &mut dst).unwrap();
            assert_relative_eq!(dst[0], expected, epsilon=1e-9);
        }

        // sensor history via wrapper (sensor dim for jointpos is 1)
        let delay_sens = model.sensor_delay()[0];
        let times_sens: Vec<MjtNum> = (0..model.sensor_history()[0][0]).map(|i| MjtNum::from(i) * timestep).collect();
        let values_sens = vec![1.0, 2.0, 3.0, 4.0];
        data.init_sensor_history(0, Some(&times_sens), &values_sens, 0.0).unwrap();

        let got = data.read_sensor_fixed::<1>(0, times_sens[1] + delay_sens, 0);
        assert_relative_eq!(got[0], values_sens[1], epsilon=1e-12);

        // interpolation path (time between samples)
        let interp_res = data.read_sensor_fixed::<1>(0, (times_sens[0] + times_sens[1]) / 2.0 + delay_sens, 1);
        assert_relative_eq!(interp_res[0], 1.5, epsilon=1e-9);
    }

    #[test]
    fn test_fwd_kinematics_and_mul_wrappers() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        let joint_info = data.joint("ball").unwrap();
        {
            let mut jv = joint_info.view_mut(&mut data);
            jv.qpos[0] = 0.42;  // set body x
            jv.qpos[1] = 0.43;  // set body y
            jv.qpos[2] = 0.44;  // set body z
            jv.qpos[3] = 1.0;   // unit quaternion
            jv.qpos[4] = 0.0;
            jv.qpos[5] = 0.0;
            jv.qpos[6] = 0.0;
        }
        data.forward_kinematics();
        let body_view = data.body("ball").unwrap().view(&data);
        assert_relative_eq!(body_view.xpos[0], 0.42, epsilon=1e-9);
        assert_relative_eq!(body_view.xpos[1], 0.43, epsilon=1e-9);
        assert_relative_eq!(body_view.xpos[2], 0.44, epsilon=1e-9);
    }

    #[test]
    fn test_qpos_view() {
        const JOINT_BALL_DOF: usize = 7;
        const BALL_INDEX: usize = 1;
        const DOF_TO_MODIFY: usize = 2;
        const MODIFIED_VALUE: f64 = 15.0;

        let model = MjModel::from_xml_string(MODEL).unwrap();
        let name = model.id_to_name(MjtObjBase::mjOBJ_JOINT, BALL_INDEX).unwrap();

        let mut data = MjData::new(&model);
        let ball2_joint_info = data.joint(name).unwrap();
        ball2_joint_info.view_mut(&mut data).qpos[DOF_TO_MODIFY] = MODIFIED_VALUE;

        assert_eq!(data.qpos()[JOINT_BALL_DOF * BALL_INDEX + DOF_TO_MODIFY], MODIFIED_VALUE);
    }

    #[test]
    fn test_contacts() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = MjData::new(&model);
        let ptr = unsafe { data.ffi_mut().contact };
        assert!(ptr.is_aligned());
        assert!(!ptr.is_null());
        assert!(data.contact().is_empty());
        data.step();

        assert!(!data.contact().is_empty());
    }

    /// A poisoned history cursor in a `set_state` payload must be rejected, and the history
    /// buffer must keep its previous contents. Without the guard MuJoCo computes
    /// `(cursor + 1 + logical) % nsample` on a negative cursor and indexes outside the buffer.
    #[test]
    fn test_set_state_rejects_out_of_range_history_cursor() {
        const HIST_MODEL: &str = r#"
<mujoco>
  <worldbody>
    <body name="body">
      <joint name="slide" type="slide"/>
      <geom size="0.1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="motor0" joint="slide" delay="0.05" nsample="6"/>
  </actuator>
</mujoco>
"#;
        let model = MjModel::from_xml_string(HIST_MODEL).unwrap();
        let mut data = model.make_data();

        let spec = MjtState::mjSTATE_HISTORY as u32;
        let mut state = data.state(spec).to_vec();
        let before = data.history().to_vec();
        assert!(!before.is_empty(), "the fixture must have a history buffer");

        // The cursor sits at offset 1 of the buffer, after the user slot.
        let address = model.actuator_historyadr()[0] as usize;
        let nsample = model.actuator_history()[0][0];

        // A round trip of the untouched state stays accepted.
        assert!(data.set_state(&state, spec).is_ok());

        for poison in [-1.0, f64::from(nsample), 1e18] {
            state[address + 1] = poison;
            let err = data.set_state(&state, spec).unwrap_err();
            assert_eq!(
                err,
                MjDataError::InvalidHistoryCursor { kind: "actuator", id: 0, nsample: nsample as usize },
                "cursor {poison} must be rejected",
            );
            assert_eq!(data.history(), before.as_slice(), "a rejected write must not change history");
        }

        // A fractional cursor is not a usable index either.
        state[address + 1] = 1.5;
        assert!(data.set_state(&state, spec).is_err());

        // Every in-range cursor stays accepted.
        for cursor in 0..nsample {
            state[address + 1] = f64::from(cursor);
            assert!(data.set_state(&state, spec).is_ok(), "cursor {cursor} must be accepted");
        }
    }

    #[test]
    fn test_init_ctrl_history_all_combinations() {
        const HIST_MODEL: &str = r#"
<mujoco>
  <worldbody>
    <body name="body">
      <joint name="slide" type="slide"/>
      <geom size="0.1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="motor0" joint="slide" delay="0.05" nsample="6"/>
  </actuator>
</mujoco>
"#;

        let model = MjModel::from_xml_string(HIST_MODEL).unwrap();
        let mut data = model.make_data();

        let times: Vec<MjtNum> = (0..6).map(|i| i as MjtNum * 0.01).collect();
        let values = vec![1.2345; 6];

        // success: times Some / None
        assert!(data.init_ctrl_history(0, Some(&times), &values).is_ok());
        assert!(data.init_ctrl_history(0, None, &values).is_ok());

        // times length mismatch -> LengthMismatch
        let bad_times = vec![0.0f64];
        let err = data.init_ctrl_history(0, Some(&bad_times), &values).unwrap_err();
        assert!(matches!(err, MjDataError::LengthMismatch { name: "times", .. }));

        // values length mismatch -> LengthMismatch
        let bad_values = vec![1.0; 5];
        let err = data.init_ctrl_history(0, Some(&times), &bad_values).unwrap_err();
        assert!(matches!(err, MjDataError::LengthMismatch { name: "values", .. }));

        // invalid actuator id -> IndexOutOfBounds
        let err = data.init_ctrl_history(99, Some(&times), &values).unwrap_err();
        assert!(matches!(err, MjDataError::IndexOutOfBounds { kind: "actuator_id", .. }));

        // read_ctrl invalid id -> IndexOutOfBounds
        let err = data.try_read_ctrl(99, times[0], 0).unwrap_err();
        assert!(matches!(err, MjDataError::IndexOutOfBounds { kind: "actuator_id", .. }));

        // actuator exists but has no history buffer -> NoHistoryBuffer
        const NO_HIST_ACT_MODEL: &str = r#"
<mujoco>
  <worldbody>
    <body>
      <joint name="slide" type="slide"/>
      <geom size="0.1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="motor0" joint="slide"/>
  </actuator>
</mujoco>
"#;
        let model2 = MjModel::from_xml_string(NO_HIST_ACT_MODEL).unwrap();
        let mut data2 = model2.make_data();
        let err = data2.init_ctrl_history(0, Some(&times), &values).unwrap_err();
        assert!(matches!(err, MjDataError::NoHistoryBuffer { kind: "actuator", id: 0 }));
    }

    #[test]
    fn test_init_sensor_history_all_combinations() {
        const HIST_SENSOR_MODEL: &str = r#"
<mujoco>
  <worldbody>
    <body name="body">
      <joint name="slide" type="slide"/>
      <geom size="0.1"/>
    </body>
  </worldbody>
  <sensor>
    <jointpos name="jointpos0" joint="slide" delay="0.025" interp="linear" nsample="4"/>
  </sensor>
</mujoco>
"#;

        let model = MjModel::from_xml_string(HIST_SENSOR_MODEL).unwrap();
        let mut data = model.make_data();

        let times_sens: Vec<MjtNum> = (0..4).map(|i| i as MjtNum * 0.01).collect();
        let values_sens = vec![std::f64::consts::E; 4]; // dim == 1 for jointpos

        // success: times Some / None
        assert!(data.init_sensor_history(0, Some(&times_sens), &values_sens, 0.0).is_ok());
        assert!(data.init_sensor_history(0, None, &values_sens, 0.0).is_ok());

        // times length mismatch -> LengthMismatch
        let bad_times = vec![0.0f64];
        let err = data.init_sensor_history(0, Some(&bad_times), &values_sens, 0.0).unwrap_err();
        assert!(matches!(err, MjDataError::LengthMismatch { name: "times", .. }));

        // values length mismatch -> LengthMismatch
        let bad_values = vec![std::f64::consts::PI; 3];
        let err = data.init_sensor_history(0, Some(&times_sens), &bad_values, 0.0).unwrap_err();
        assert!(matches!(err, MjDataError::LengthMismatch { name: "values", .. }));

        // invalid sensor id -> IndexOutOfBounds
        let err = data.init_sensor_history(99, Some(&times_sens), &values_sens, 0.0).unwrap_err();
        assert!(matches!(err, MjDataError::IndexOutOfBounds { kind: "sensor_id", .. }));

        // read_sensor invalid id -> IndexOutOfBounds
        let err: Result<[MjtNum; 1], MjDataError> = data.try_read_sensor_fixed::<1>(99, times_sens[0], 0);
        assert!(matches!(err.unwrap_err(), MjDataError::IndexOutOfBounds { kind: "sensor_id", .. }));

        // sensor exists but has no history buffer -> NoHistoryBuffer
        const NO_HIST_SENS_MODEL: &str = r#"
<mujoco>
  <worldbody>
    <body>
      <joint name="slide" type="slide"/>
      <geom size="0.1"/>
    </body>
  </worldbody>
  <sensor>
    <jointpos name="jointpos0" joint="slide"/>
  </sensor>
</mujoco>
"#;
        let model2 = MjModel::from_xml_string(NO_HIST_SENS_MODEL).unwrap();
        let mut data2 = model2.make_data();
        let err = data2.init_sensor_history(0, Some(&times_sens), &values_sens, 0.0).unwrap_err();
        assert!(matches!(err, MjDataError::NoHistoryBuffer { kind: "sensor", id: 0 }));
    }

    #[test]
    fn test_read_sensor_variants() {
        // Model with a delayed sensor (history enabled) so we can test both
        // Cow::Borrowed (exact time match) and Cow::Owned (interpolation) paths.
        const HIST_MODEL: &str = r#"
<mujoco>
  <option timestep="0.015625"/>
  <worldbody>
    <body>
      <joint name="slide" type="slide"/>
      <geom size="0.1"/>
    </body>
  </worldbody>
  <sensor>
    <jointpos name="jp" joint="slide" delay="0.03125" interp="linear" nsample="4"/>
  </sensor>
</mujoco>
"#;
        let model = MjModel::from_xml_string(HIST_MODEL).unwrap();
        let mut data = model.make_data();
        let delay = model.sensor_delay()[0];

        // Seed the history buffer with known distinct values.
        let timestep = model.opt().timestep;
        let hist_times: Vec<_> = (0..model.sensor_history()[0][0]).map(|i| MjtNum::from(i) * timestep).collect();
        let values = vec![10.0, 20.0, 30.0, 40.0]; // dim==1 for jointpos
        data.init_sensor_history(0, Some(&hist_times), &values, 0.0).unwrap();

        // mj_readSensor internally reads at (time - delay), so to read history
        // entry at hist_times[i] we must pass time = hist_times[i] + delay.

        // exact match -> Cow::Borrowed
        let query_time = hist_times[2] + delay;
        let cow = data.read_sensor(0, query_time, 0);
        assert_eq!(cow.len(), 1);
        assert_relative_eq!(cow[0], 30.0, epsilon = 1e-12);
        assert!(matches!(cow, std::borrow::Cow::Borrowed(_)),
                "exact match should yield Cow::Borrowed");
        // exact match with interpolation requested -> still Cow::Borrowed
        let cow = data.read_sensor(0, query_time, 1);
        assert_relative_eq!(cow[0], 30.0, epsilon = 1e-12);
        assert!(matches!(cow, std::borrow::Cow::Borrowed(_)),
                "exact match with interp=1 should yield Cow::Borrowed");

        // interpolation -> Cow::Owned
        // midpoint between hist_times[1] and hist_times[2]
        let interp_query = (hist_times[1] + hist_times[2]) / 2.0 + delay;
        let cow_interp = data.read_sensor(0, interp_query, 1);
        assert_eq!(cow_interp.len(), 1);
        assert_relative_eq!(cow_interp[0], 25.0, epsilon = 1e-6); // linear interp of 20 and 30
        assert!(matches!(cow_interp, std::borrow::Cow::Owned(_)),
                "interpolation should yield Cow::Owned");

        // read_sensor_fixed<N>: exact match (stack array)
        let arr_exact: [f64; 1] = data.read_sensor_fixed(0, query_time, 0);
        assert_relative_eq!(arr_exact[0], 30.0, epsilon = 1e-12);

        // read_sensor_fixed<N>: interpolation (stack array)
        let arr_interp: [f64; 1] = data.read_sensor_fixed(0, interp_query, 1);
        assert_relative_eq!(arr_interp[0], 25.0, epsilon = 1e-6);

        // read_sensor_fixed<N>: wrong N -> Err(LengthMismatch)
        let err: Result<[MjtNum; 3], MjDataError> = data.try_read_sensor_fixed::<3>(0, query_time, 0);
        assert!(matches!(err.unwrap_err(), MjDataError::LengthMismatch { name: "N", .. }));

        // read_sensor_into: exact match
        let mut buf = [0.0; 1];
        data.read_sensor_into(0, hist_times[0] + delay, 0, &mut buf).unwrap();
        assert_relative_eq!(buf[0], 10.0, epsilon = 1e-12);

        // read_sensor_into: interpolation
        let mut buf2 = [0.0; 1];
        data.read_sensor_into(0, interp_query, 1, &mut buf2).unwrap();
        assert_relative_eq!(buf2[0], 25.0, epsilon = 1e-6);

        // read_sensor_into: buffer too small -> Err(LengthMismatch)
        let mut tiny: [MjtNum; 0] = [];
        let err = data.read_sensor_into(0, hist_times[0] + delay, 0, &mut tiny).unwrap_err();
        assert!(matches!(err, MjDataError::LengthMismatch { name: "dst", .. }));

        // read_sensor_into: buffer too large -> Err(LengthMismatch)
        let mut big = [0.0; 4];
        let err = data.read_sensor_into(0, hist_times[3] + delay, 0, &mut big).unwrap_err();
        assert!(matches!(err, MjDataError::LengthMismatch { name: "dst", .. }));

        // invalid sensor id -> IndexOutOfBounds for all methods
        let err: Result<[MjtNum; 1], MjDataError> = data.try_read_sensor_fixed::<1>(99, 0.0, 0);
        assert!(matches!(err.unwrap_err(), MjDataError::IndexOutOfBounds { kind: "sensor_id", .. }));
        let err = data.try_read_sensor(99, 0.0, 0).unwrap_err();
        assert!(matches!(err, MjDataError::IndexOutOfBounds { kind: "sensor_id", .. }));
        let err = data.read_sensor_into(99, 0.0, 0, &mut buf).unwrap_err();
        assert!(matches!(err, MjDataError::IndexOutOfBounds { kind: "sensor_id", .. }));

        // read_sensor_fixed<N>, read_sensor, and read_sensor_into agree for all history times
        for &t in &hist_times {
            let query = t + delay;
            let arr = data.read_sensor_fixed::<1>(0, query, 0);
            let cow_val = data.read_sensor(0, query, 0);
            let mut into_val = [0.0; 1];
            data.read_sensor_into(0, query, 0, &mut into_val).unwrap();
            assert_relative_eq!(arr[0], cow_val[0], epsilon = 1e-12);
            assert_relative_eq!(arr[0], into_val[0], epsilon = 1e-12);
        }
    }

    #[test]
    fn test_multi_ray_zero_rays() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();
        let pos = [0.0; 3];
        let ray_vecs: Vec<[MjtNum; 3]> = Vec::new();

        // ensure calling with zero rays returns empty vectors and does not crash
        let (gids, dists) = data.multi_ray(&pos, &ray_vecs, None, false, None, 10.0, None);
        assert!(gids.is_empty());
        assert!(dists.is_empty());
    }

    #[test]
    fn test_multi_ray_normals_length_mismatch() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();
        let pos = [0.0; 3];
        let ray_vecs = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]];
        let mut bad_normals = vec![[0.0; 3]; 2]; // length 2 != 3

        let res = data.try_multi_ray(&pos, &ray_vecs, None, false, None, 10.0, Some(&mut bad_normals));
        assert!(res.is_err());
        assert!(matches!(res.unwrap_err(), MjDataError::LengthMismatch { name: "normals_out", .. }));
    }

    #[test]
    fn test_copy_state_from_data() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data1 = model.make_data();
        let mut data2 = model.make_data();

        data1.set_time(1.23);
        data2.copy_state_from_data(&data1, MjtState::mjSTATE_TIME as u32).unwrap();

        assert_eq!(data2.time(), 1.23);
    }

    #[test]
    #[should_panic]
    fn test_ray_flex() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let data = model.make_data();
        let pos = [0.0; 3];
        let vec = [1.0, 0.0, 0.0];

        // Model has no flexes, so any flexid is out of bounds.
        data.ray_flex(0, false, false, false, false, 0, &pos, &vec, None, None);
    }

    #[test]
    fn test_ray_mesh_hfield() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        let mesh_id = model.geom("mesh_cube").unwrap().id;
        let hfield_id = model.geom("hfield_terrain").unwrap().id;

        data.forward_kinematics();

        // Ray should hit mesh (centered at 2,2,0.5, size 1x1x1)
        // Top surface of the mesh is at z=0.5 + 0.5 = 1.0.
        // Ray starts at z=5.0 and goes straight down [0, 0, -1].
        // Intersection should be at exactly distance 4.0.
        let mesh_dist = data.ray_mesh(mesh_id, &[2.0, 2.0, 5.0], &[0.0, 0.0, -1.0], None);
        assert_relative_eq!(mesh_dist, 4.0, epsilon=1e-5);

        // Ray should hit hfield (centered at -2,-2,0)
        // Default hfield with no data acts as a plane at z=0.
        // Intersection should be at exactly distance 5.0.
        let hfield_dist = data.ray_hfield(hfield_id, &[-2.0, -2.0, 5.0], &[0.0, 0.0, -1.0], None);
        assert_relative_eq!(hfield_dist, 5.0, epsilon=1e-5);
    }

    #[test]
    fn test_apply_ft() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();
        let nv = model.nv() as usize;
        let body_id = model.body("ball").unwrap().id;
        let mut qfrc = vec![0.0; nv];

        data.forward();

        // Apply force/torque at the ball's center of mass (pos = [0.2, 0.2, 0.1]) in global frame
        let force = [1.5, 2.5, 3.5];
        let torque = [0.1, 0.2, 0.3];
        let point = [0.2, 0.2, 0.1];

        data.apply_ft(&force, &torque, &point, body_id, &mut qfrc).unwrap();

        // The "ball" has a free joint.
        // In MuJoCo, for a free joint, the first 3 DOFs are translation (linear),
        // and the next 3 are the rotational DOFs.
        // Since we applied it exactly at the COM, there should be no induced torque from the force position.
        let dof_adr = model.body_dofadr()[body_id] as usize;
        assert!((qfrc[dof_adr] - 1.5).abs() < 1e-5);
        assert!((qfrc[dof_adr + 1] - 2.5).abs() < 1e-5);
        assert!((qfrc[dof_adr + 2] - 3.5).abs() < 1e-5);
        assert!((qfrc[dof_adr + 3] - 0.1).abs() < 1e-5);
        assert!((qfrc[dof_adr + 4] - 0.2).abs() < 1e-5);
        assert!((qfrc[dof_adr + 5] - 0.3).abs() < 1e-5);
    }

    #[test]
    #[should_panic(expected = "the model is not compatible")]
    fn test_signature_mismatch_panics() {
        let model1 = MjModel::from_xml_string("<mujoco><worldbody><body name='b1'><joint name='j1' type='free'/><geom size='0.1' mass='1'/></body></worldbody></mujoco>").unwrap();
        let model2 = MjModel::from_xml_string("<mujoco><worldbody><body name='b1'><joint name='j1' type='free'/><geom size='0.1' mass='1'/></body><body name='extra'/></worldbody></mujoco>").unwrap();

        let data1 = model1.make_data();
        let joint_info1 = data1.joint("j1").unwrap();

        // This should panic because joint_info1 was created from model1, but we are viewing it with model2/data2
        let data2 = model2.make_data();
        let _view = joint_info1.view(&data2);
    }

    #[test]
    #[should_panic(expected = "the model is not compatible")]
    fn test_signature_mismatch_reversed_joints() {
        let model1 = MjModel::from_xml_string("<mujoco><worldbody><body name='b1'><joint name='j1' type='free'/><geom size='0.1' mass='1'/></body><body name='b2'><joint name='j2' type='ball'/><geom size='0.1' mass='1'/></body></worldbody></mujoco>").unwrap();
        let model2 = MjModel::from_xml_string("<mujoco><worldbody><body name='b1'><joint name='j2' type='ball'/><geom size='0.1' mass='1'/></body><body name='b2'><joint name='j1' type='free'/><geom size='0.1' mass='1'/></body></worldbody></mujoco>").unwrap();

        let data1 = model1.make_data();
        let joint_info1 = data1.joint("j1").unwrap();

        // This should panic because the kinematic tree is structurally different
        let data2 = model2.make_data();
        let _view = joint_info1.view(&data2);
    }

    #[test]
    #[should_panic(expected = "the model is not compatible")]
    fn test_signature_mismatch_view_mut_panics() {
        let model1 = MjModel::from_xml_string("<mujoco><worldbody><body name='b1'><joint name='j1' type='free'/><geom size='0.1' mass='1'/></body></worldbody></mujoco>").unwrap();
        let model2 = MjModel::from_xml_string("<mujoco><worldbody><body name='b1'><joint name='j1' type='free'/><geom size='0.1' mass='1'/></body><body name='extra'/></worldbody></mujoco>").unwrap();

        let data1 = model1.make_data();
        let joint_info1 = data1.joint("j1").unwrap();

        let mut data2 = model2.make_data();
        let _view = joint_info1.view_mut(&mut data2);
    }


    /// Two models that differ only in `nuserdata` share a signature, and `nuserdata` sizes
    /// `mjData::userdata`. The swap must fail, or `userdata()` returns a slice past the buffer.
    #[test]
    fn test_try_swap_model_rejects_unpinned_size() {
        const BODY: &str = "<worldbody><body name='b1'><joint type='free'/><geom size='0.1'/></body></worldbody>";
        let plain = Box::new(MjModel::from_xml_string(&format!("<mujoco>{BODY}</mujoco>")).unwrap());
        let userdata = Box::new(
            MjModel::from_xml_string(&format!("<mujoco><size nuserdata='2000'/>{BODY}</mujoco>")).unwrap()
        );
        assert_eq!(plain.signature(), userdata.signature(), "the pair must share a signature");

        let mut data = MjData::new(plain);
        let buffer_len = data.userdata().len();
        let err = data.try_swap_model(userdata).unwrap_err();
        assert!(matches!(err, MjDataError::IncompatibleModel { .. }), "got {err:?}");
        assert_eq!(data.userdata().len(), buffer_len);
    }


    /// `update_layout` re-points an `Info` at a second `MjData`, so a later view test compares a
    /// pointer instead of the whole snapshot. It must refuse a model that is not compatible, and
    /// it must leave the `Info` usable when it refuses.
    #[test]
    fn test_info_update_layout_accepts_only_a_compatible_model() {
        let sensor_model = |first: u32, second: u32| MjModel::from_xml_string(&format!(
            "<mujoco><worldbody><body name='b1'><joint name='j' type='hinge'/><geom size='0.1'/>\
             </body></worldbody><sensor><user name='u1' dim='{first}' objtype='body' objname='b1'/>\
             <user name='u2' dim='{second}' objtype='body' objname='b1'/></sensor></mujoco>"
        )).unwrap();

        let model = sensor_model(3, 1);
        let data = model.make_data();
        let mut info = data.sensor("u1").unwrap();

        // A second data built from an equal but separate model: compatible, no shared snapshot.
        let twin = sensor_model(3, 1);
        let twin_data = twin.make_data();
        assert!(info.try_view(&twin_data).is_ok());
        info.update_layout(&twin_data).unwrap();
        assert_eq!(info.view(&twin_data).data.len(), 3, "the cached range must survive");

        // The redistributed split moves the first sensor, so the re-point must fail.
        let swapped = sensor_model(1, 3);
        let swapped_data = swapped.make_data();
        assert!(info.update_layout(&swapped_data).is_err());
        assert_eq!(info.view(&data).data.len(), 3, "a refused re-point must not disturb the Info");
    }

    /// A `bodyexclude` id above `i32::MAX` must panic.
    #[test]
    #[cfg(target_pointer_width = "64")]
    fn test_ray_body_exclude_above_i32_panics() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();
        let (pnt, vec) = ([0.0; 3], [1.0, 0.0, 0.0]);

        // 1 << 32 wraps to 0 (the world body) under a plain `as i32` cast.
        let ray = std::panic::catch_unwind(std::panic::AssertUnwindSafe(
            || data.ray(&pnt, &vec, None, true, Some(1 << 32), None)
        ));
        assert!(ray.is_err());
        let multi = std::panic::catch_unwind(std::panic::AssertUnwindSafe(
            || data.multi_ray(&pnt, &[vec], None, true, Some(1 << 32), 10.0, None)
        ));
        assert!(multi.is_err());
    }

    #[test]
    fn test_ray_zero_direction_reports_no_intersection() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        let mut normal = [1.0; 3];
        let (geom_id, distance) = data.ray(&[0.0; 3], &[0.0; 3], None, false, None, Some(&mut normal));
        assert_eq!(geom_id, None);
        assert_eq!(distance, -1.0);
        assert_eq!(normal, [0.0; 3]);

        let (geom_ids, distances) = data.multi_ray(&[0.0; 3], &[[0.0; 3]], None, false, None, 10.0, None);
        assert_eq!(geom_ids, vec![None]);
        assert_eq!(distances, vec![-1.0]);
    }

    #[test]
    fn test_signature_match_physics_param_change() {
        let model1 = MjModel::from_xml_string("<mujoco><worldbody><body name='b1'><joint name='j1' type='free'/><geom size='0.1' mass='1'/></body></worldbody></mujoco>").unwrap();
        let model2 = MjModel::from_xml_string("<mujoco><worldbody><body name='b1'><joint name='j1' type='free'/><geom size='0.1' mass='2'/></body></worldbody></mujoco>").unwrap();

        let data1 = model1.make_data();
        let joint_info1 = data1.joint("j1").unwrap();

        // This should NOT panic because only physics parameters changed, the tree is the same
        let data2 = model2.make_data();
        let _view = joint_info1.view(&data2);
    }

    #[test]
    fn test_act_mixed_stateful_stateless() {
        // muscle at id=0 (stateful, actnum=1), motor at id=1 (stateless, actnum=0)
        // This tests mj_model_dyn_range! with na path: actadr[0]=0, actadr[1]=-1
        // If bug exists: end_addr = (-1i32) as usize = usize::MAX -> overflow
        let xml = "<mujoco><option timestep=\"0.002\"/>\
<worldbody><body name=\"b\"><joint name=\"j1\" type=\"slide\" range=\"-1 1\" limited=\"true\"/>\
<joint name=\"j2\" type=\"slide\"/><geom size=\"0.1\" mass=\"1\"/></body></worldbody>\
<actuator><muscle name=\"m1\" joint=\"j1\" lengthrange=\"0 1\"/><motor name=\"m2\" joint=\"j2\"/></actuator></mujoco>";
        let model = MjModel::from_xml_string(xml).unwrap();
        let data = model.make_data();
        let actadr = model.actuator_actadr();
        let actnum = model.actuator_actnum();
        eprintln!("actadr[0]={} actadr[1]={}", actadr[0], actadr[1]);
        eprintln!("actnum[0]={} actnum[1]={}", actnum[0], actnum[1]);
        // muscle (m1) should have an act view with exactly actnum[0] elements
        let info_m1 = data.actuator("m1").unwrap();
        let view_m1 = info_m1.view(&data);
        let act_m1 = view_m1.act.as_ref().expect("muscle must have an act view (bug: overflow sets it to None/garbage)");
        assert_eq!(act_m1.len(), actnum[0] as usize,
            "muscle act len wrong: expected {} got {} (overflow bug?)", actnum[0], act_m1.len());
        // motor (m2) should have no act view
        let info_m2 = data.actuator("m2").unwrap();
        let view_m2 = info_m2.view(&data);
        assert!(view_m2.act.is_none(), "motor must have no act view");
    }

    /// Tests `mj_model_dyn_range!` with mixed joint types (free/ball/slide),
    /// verifying that qpos and qvel view lengths match per-joint DOF counts.
    #[test]
    fn test_view_indices_mixed_joint_types() {
        const MIXED_MODEL: &str = "
<mujoco>
  <worldbody>
    <body name='b_free'>
      <joint name='j_free' type='free'/>
      <geom size='0.1' mass='1'/>
    </body>
    <body name='b_ball'>
      <joint name='j_ball' type='ball'/>
      <geom size='0.1' mass='1'/>
    </body>
    <body name='b_slide'>
      <joint name='j_slide' type='slide'/>
      <geom size='0.1' mass='1'/>
    </body>
  </worldbody>
</mujoco>";

        let model = MjModel::from_xml_string(MIXED_MODEL).unwrap();
        let data = model.make_data();

        // free: 7 qpos, 6 qvel; ball: 4 qpos, 3 qvel; slide: 1 qpos, 1 qvel
        let jfree = data.joint("j_free").unwrap();
        let jball = data.joint("j_ball").unwrap();
        let jslide = data.joint("j_slide").unwrap();

        let vfree = jfree.view(&data);
        let vball = jball.view(&data);
        let vslide = jslide.view(&data);

        assert_eq!(vfree.qpos.len(), 7);
        assert_eq!(vfree.qvel.len(), 6);
        assert_eq!(vball.qpos.len(), 4);
        assert_eq!(vball.qvel.len(), 3);
        assert_eq!(vslide.qpos.len(), 1);
        assert_eq!(vslide.qvel.len(), 1);

        // Total should equal model nq and nv
        assert_eq!(model.ffi().nq as usize, 7 + 4 + 1);
        assert_eq!(model.ffi().nv as usize, 6 + 3 + 1);
    }

    /// Tests `info_method!` stride correctness for body data views:
    /// xpos=3, xmat=9, xquat=4, cinert=10, cvel=6.
    #[test]
    fn test_body_data_view_stride_lengths() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let data = model.make_data();

        let ball = data.body("ball").unwrap();
        let ball2 = data.body("ball2").unwrap();

        let v1 = ball.view(&data);
        let v2 = ball2.view(&data);

        // Stride correctness
        assert_eq!(v1.xpos.len(), 3);
        assert_eq!(v1.xmat.len(), 9);
        assert_eq!(v1.xquat.len(), 4);
        assert_eq!(v1.cinert.len(), 10);
        assert_eq!(v1.cvel.len(), 6);

        // Non-aliasing: different bodies must have distinct slices
        assert_ne!(v1.xpos.as_ptr(), v2.xpos.as_ptr());
        assert_ne!(v1.cvel.as_ptr(), v2.cvel.as_ptr());
    }

    /// Tests `getter_setter!` for MjtNum time: set, get, and builder roundtrip.
    #[test]
    fn test_time_getter_setter_roundtrip() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        assert_relative_eq!(data.time(), 0.0, epsilon = 1e-15);

        data.set_time(std::f64::consts::PI);
        assert_relative_eq!(data.time(), std::f64::consts::PI, epsilon = 1e-15);

        let data2 = model.make_data().with_time(std::f64::consts::E);
        assert_relative_eq!(data2.time(), std::f64::consts::E, epsilon = 1e-15);
    }

    /// Tests that `jac` returns `IndexOutOfBounds` for invalid body IDs.
    #[test]
    fn test_jac_invalid_body_id() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let data = model.make_data();
        let point = [0.0; 3];

        // Too-large ID
        let err = data.try_jac(true, true, &point, 9999).unwrap_err();
        assert!(matches!(err, MjDataError::IndexOutOfBounds { kind: "body_id", .. }));
    }

    /// Tests that `object_velocity` returns `UnsupportedObjectType` for unsupported types
    /// and `IndexOutOfBounds` for out-of-range IDs.
    #[test]
    fn test_object_velocity_error_paths() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let data = model.make_data();

        // Unsupported type (mjOBJ_JOINT is not in the match arms)
        let err = data.try_object_velocity(MjtObjBase::mjOBJ_JOINT, 0, false).unwrap_err();
        assert_eq!(err, MjDataError::UnsupportedObjectType(MjtObjBase::mjOBJ_JOINT));

        // Out-of-range body ID
        let err = data.try_object_velocity(MjtObjBase::mjOBJ_BODY, 9999, false).unwrap_err();
        assert!(matches!(err, MjDataError::IndexOutOfBounds { kind: "obj_id", .. }));
    }

    /// Tests that state flags select only their subset: setting QPOS must not clobber qvel.
    #[test]
    fn test_state_spec_flags_select_subsets() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        // Give data some known non-zero qvel
        let jinfo = data.joint("ball").unwrap();
        jinfo.view_mut(&mut data).qvel[0] = 42.0;
        let original_qvel0 = jinfo.view(&data).qvel[0];

        // Now overwrite only QPOS from a fresh data instance
        let fresh = model.make_data();
        data.copy_state_from_data(&fresh, MjtState::mjSTATE_QPOS as u32).unwrap();

        // qvel should be untouched
        assert_relative_eq!(jinfo.view(&data).qvel[0], original_qvel0, epsilon = 1e-15);
    }

    /// Tests `copy_state_from_data` returns `IncompatibleModel` for mismatched models.
    #[test]
    fn test_copy_state_signature_mismatch() {
        let model1 = MjModel::from_xml_string("<mujoco><worldbody><body><joint type='free'/><geom size='0.1'/></body></worldbody></mujoco>").unwrap();
        let model2 = MjModel::from_xml_string("<mujoco><worldbody><body><joint type='slide'/><geom size='0.1'/></body></worldbody></mujoco>").unwrap();

        let data1 = model1.make_data();
        let mut data2 = model2.make_data();

        let err = data2.copy_state_from_data(&data1, MjtState::mjSTATE_FULLPHYSICS as u32).unwrap_err();
        match err {
            MjDataError::IncompatibleModel { source, destination } => {
                assert_ne!(source, destination);
            }
            other => panic!("expected IncompatibleModel, got {:?}", other),
        }
    }

    /// Tests `copy_state_from_data` with full physics: time, qpos, qvel all match.
    #[test]
    fn test_copy_state_full_physics() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data1 = model.make_data();
        let mut data2 = model.make_data();

        // Evolve data1
        data1.set_time(1.0);
        data1.joint("ball").unwrap().view_mut(&mut data1).qpos[0] = 5.0;
        data1.joint("ball").unwrap().view_mut(&mut data1).qvel[0] = 3.0;

        data2.copy_state_from_data(&data1, MjtState::mjSTATE_FULLPHYSICS as u32).unwrap();

        assert_relative_eq!(data2.time(), 1.0, epsilon = 1e-15);
        assert_relative_eq!(data2.qpos()[0], 5.0, epsilon = 1e-15);
        assert_relative_eq!(data2.qvel()[0], 3.0, epsilon = 1e-15);
    }

    /**************************************************************************/
    // Force-cast macro correctness tests
    /**************************************************************************/

    /// A richer model for force-cast tests: free joint, slide joint, equalities,
    /// mocap body, tendon, multiple geom types, sensors, contacts.
    const FORCE_MODEL: &str = "
<mujoco>
  <worldbody>
    <body name='b_free' pos='1 2 3'>
        <joint name='j_free' type='free'/>
        <geom name='g_sphere' type='sphere' size='0.1' mass='1'/>
    </body>

    <body name='b_slide' pos='0 0 5'>
        <joint name='j_slide' type='slide' axis='0 0 1' range='-1 1' limited='true'/>
        <geom name='g_box' type='box' size='0.1 0.2 0.3' mass='1'/>
        <site name='s1' pos='0 0 0' size='0.05'/>
    </body>

    <body name='b_hinge' pos='0 5 0'>
        <joint name='j_hinge' type='hinge' axis='0 1 0'/>
        <geom name='g_capsule' type='capsule' size='0.1 0.5' mass='1'/>
        <site name='s2' pos='0 0 0' size='0.05'/>
    </body>

    <body name='mocap_body' mocap='true' pos='10 10 10'>
        <geom name='g_mocap' type='sphere' size='0.01' contype='0' conaffinity='0'/>
    </body>

    <geom name='floor' type='plane' size='50 50 1'/>
  </worldbody>

  <equality>
      <connect name='eq1' body1='b_slide' body2='b_hinge' anchor='0 0 0'/>
      <connect name='eq2' body1='b_hinge' body2='b_slide' anchor='1 2 3'/>
  </equality>

  <tendon>
      <spatial name='ten1'>
          <site site='s1'/>
          <site site='s2'/>
      </spatial>
  </tendon>

  <actuator>
      <motor name='motor_slide' joint='j_slide'/>
  </actuator>

  <sensor>
      <touch name='touch_sensor' site='s1'/>
  </sensor>
</mujoco>";

    /// Verifies [force]-cast array grouping: xpos returns &[[MjtNum; 3]]
    /// with the correct number of elements and matching raw FFI data.
    #[test]
    fn test_force_cast_xpos_array_grouping() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;
        let xpos = data.xpos();

        // The force-cast from *mut f64 -> *mut [MjtNum; 3] must produce
        // exactly nbody elements of [f64; 3].
        assert_eq!(xpos.len(), nbody, "xpos slice len must equal nbody");

        // Cross-validate every element against the raw FFI pointer.
        for i in 0..nbody {
            for j in 0..3 {
                let ffi_val = unsafe { *data.ffi().xpos.add(i * 3 + j) };
                assert_eq!(xpos[i][j], ffi_val,
                    "xpos[{}][{}] mismatch: slice={} ffi={}", i, j, xpos[i][j], ffi_val);
            }
        }
    }

    /// Verifies [force]-cast for xmat (&[[MjtNum; 9]]) and xquat (&[[MjtNum; 4]]).
    #[test]
    fn test_force_cast_xmat_xquat_grouping() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;
        let xmat = data.xmat();
        let xquat = data.xquat();

        assert_eq!(xmat.len(), nbody);
        assert_eq!(xquat.len(), nbody);

        // xmat stride = 9
        for i in 0..nbody {
            for j in 0..9 {
                let ffi_val = unsafe { *data.ffi().xmat.add(i * 9 + j) };
                assert_eq!(xmat[i][j], ffi_val,
                    "xmat[{}][{}] mismatch", i, j);
            }
        }

        // xquat stride = 4
        for i in 0..nbody {
            for j in 0..4 {
                let ffi_val = unsafe { *data.ffi().xquat.add(i * 4 + j) };
                assert_eq!(xquat[i][j], ffi_val,
                    "xquat[{}][{}] mismatch", i, j);
            }
        }
    }

    /// Verifies [force]-cast for cinert (&[[MjtNum; 10]]) - the widest array grouping.
    #[test]
    fn test_force_cast_cinert_10_element_grouping() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;
        let cinert = data.cinert();
        assert_eq!(cinert.len(), nbody);

        for i in 0..nbody {
            for j in 0..10 {
                let ffi_val = unsafe { *data.ffi().cinert.add(i * 10 + j) };
                assert_eq!(cinert[i][j], ffi_val,
                    "cinert[{}][{}] mismatch", i, j);
            }
        }
    }

    /// Verifies [force]-cast for cvel (&[[MjtNum; 6]]) and xfrc_applied (&[[MjtNum; 6]]).
    #[test]
    fn test_force_cast_6_element_groupings() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;

        // cvel: [MjtNum; 6]
        let cvel = data.cvel();
        assert_eq!(cvel.len(), nbody);
        for i in 0..nbody {
            for j in 0..6 {
                let ffi_val = unsafe { *data.ffi().cvel.add(i * 6 + j) };
                assert_eq!(cvel[i][j], ffi_val, "cvel[{}][{}] mismatch", i, j);
            }
        }

        // xfrc_applied: [MjtNum; 6]
        let xfrc = data.xfrc_applied();
        assert_eq!(xfrc.len(), nbody);
        for i in 0..nbody {
            for j in 0..6 {
                let ffi_val = unsafe { *data.ffi().xfrc_applied.add(i * 6 + j) };
                assert_eq!(xfrc[i][j], ffi_val, "xfrc_applied[{}][{}] mismatch", i, j);
            }
        }
    }

    /// Verifies [force]-cast for mocap_pos (&[[MjtNum; 3]]) and mocap_quat (&[[MjtNum; 4]]).
    #[test]
    fn test_force_cast_mocap_arrays() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let data = model.make_data();

        let nmocap = model.ffi().nmocap as usize;
        assert!(nmocap > 0, "test model must have at least one mocap body");

        let mocap_pos = data.mocap_pos();
        let mocap_quat = data.mocap_quat();

        assert_eq!(mocap_pos.len(), nmocap);
        assert_eq!(mocap_quat.len(), nmocap);

        // The mocap body was placed at pos='10 10 10'
        assert_relative_eq!(mocap_pos[0][0], 10.0, epsilon = 1e-9);
        assert_relative_eq!(mocap_pos[0][1], 10.0, epsilon = 1e-9);
        assert_relative_eq!(mocap_pos[0][2], 10.0, epsilon = 1e-9);

        // Default quaternion is identity [1, 0, 0, 0]
        assert_relative_eq!(mocap_quat[0][0], 1.0, epsilon = 1e-9);
        assert_relative_eq!(mocap_quat[0][1], 0.0, epsilon = 1e-9);
        assert_relative_eq!(mocap_quat[0][2], 0.0, epsilon = 1e-9);
        assert_relative_eq!(mocap_quat[0][3], 0.0, epsilon = 1e-9);

        // Cross-validate with FFI
        for i in 0..nmocap {
            for j in 0..3 {
                assert_eq!(mocap_pos[i][j], unsafe { *data.ffi().mocap_pos.add(i * 3 + j) });
            }
            for j in 0..4 {
                assert_eq!(mocap_quat[i][j], unsafe { *data.ffi().mocap_quat.add(i * 4 + j) });
            }
        }
    }

    /// Verifies that the eq_active bool slice matches the raw FFI pointer values.
    #[test]
    fn test_force_cast_eq_active_bool() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        let neq = model.ffi().neq as usize;
        assert_eq!(neq, 2, "test model must have exactly 2 equality constraints");

        // Equality constraints are active by default
        let eq_active = data.eq_active();
        assert_eq!(eq_active.len(), neq);
        assert!(eq_active[0]);
        assert!(eq_active[1]);

        // Cross-validate with the raw FFI pointer
        for i in 0..neq {
            let raw_val = unsafe { *data.ffi().eq_active.add(i) };
            assert_eq!(eq_active[i], raw_val,
                "eq_active[{}]: bool={} raw={}", i, eq_active[i], raw_val);
        }

        // Disable one via mutable force-cast
        data.eq_active_mut()[0] = false;
        assert!(!data.eq_active()[0]);
        assert!(data.eq_active()[1]);

        // Verify FFI side was actually modified
        let raw_val = unsafe { *data.ffi().eq_active.add(0) };
        assert!(!raw_val, "disabling eq_active[0] must write false to FFI");
    }

    /// Verifies [force]-cast mutable roundtrip for xfrc_applied and mocap_pos.
    #[test]
    fn test_force_cast_mutable_roundtrip() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        let nbody = model.ffi().nbody as usize;
        assert!(nbody > 1);

        // Write a known pattern into xfrc_applied via mutable force-cast
        let body_idx = 1; // first non-world body
        data.xfrc_applied_mut()[body_idx] = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];

        // Read back via immutable force-cast
        let xfrc = data.xfrc_applied();
        assert_eq!(xfrc[body_idx], [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);

        // Verify all 6 elements individually against raw FFI
        for j in 0..6 {
            let ffi_val = unsafe { *data.ffi().xfrc_applied.add(body_idx * 6 + j) };
            assert_eq!(ffi_val, (j + 1) as f64,
                "xfrc_applied FFI[{}] mismatch", j);
        }

        // Mocap pos write/read roundtrip
        let nmocap = model.ffi().nmocap as usize;
        if nmocap > 0 {
            data.mocap_pos_mut()[0] = [99.0, 88.0, 77.0];
            assert_eq!(data.mocap_pos()[0], [99.0, 88.0, 77.0]);
            for j in 0..3 {
                let ffi_val = unsafe { *data.ffi().mocap_pos.add(j) };
                assert_eq!(ffi_val, [99.0, 88.0, 77.0][j]);
            }
        }
    }

    /// Verifies force-cast for body view fields (xpos, xquat, xmat, cinert, cvel)
    /// have the correct stride and match FFI data.
    #[test]
    fn test_force_cast_body_view_strides_and_values() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let body_info = data.body("b_free").unwrap();
        let view = body_info.view(&data);

        // Stride correctness (all derived from [force] grouping)
        assert_eq!(view.xpos.len(), 3);
        assert_eq!(view.xquat.len(), 4);
        assert_eq!(view.xmat.len(), 9);
        assert_eq!(view.xipos.len(), 3);
        assert_eq!(view.ximat.len(), 9);
        assert_eq!(view.cinert.len(), 10);
        assert_eq!(view.cvel.len(), 6);
        assert_eq!(view.xfrc_applied.len(), 6);
        assert_eq!(view.crb.len(), 10);
        assert_eq!(view.subtree_com.len(), 3);
        assert_eq!(view.subtree_linvel.len(), 3);
        assert_eq!(view.subtree_angmom.len(), 3);
        assert_eq!(view.cacc.len(), 6);
        assert_eq!(view.cfrc_int.len(), 6);
        assert_eq!(view.cfrc_ext.len(), 6);

        // The body was placed at pos='1 2 3' with a free joint;
        // after forward(), xpos should reflect position from qpos
        let body_id = body_info.id;
        for j in 0..3 {
            let ffi_val = unsafe { *data.ffi().xpos.add(body_id * 3 + j) };
            assert_eq!(view.xpos[j], ffi_val,
                "body view xpos[{}] must match FFI xpos", j);
        }
    }

    /// Verifies that the body data view for the world body (id=0) works correctly.
    /// Edge case: world body has special status in MuJoCo.
    #[test]
    fn test_force_cast_world_body_view() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        // The world body (id=0) has name "world" in MuJoCo >= 3.x
        let world_info = data.body("world").unwrap();
        assert_eq!(world_info.id, 0);
        let view = world_info.view(&data);

        // World body xpos = [0, 0, 0]
        assert_eq!(view.xpos[..], [0.0, 0.0, 0.0]);
        // World body xquat = [1, 0, 0, 0] (identity)
        assert_relative_eq!(view.xquat[0], 1.0, epsilon = 1e-9);
        assert_relative_eq!(view.xquat[1], 0.0, epsilon = 1e-9);
        assert_relative_eq!(view.xquat[2], 0.0, epsilon = 1e-9);
        assert_relative_eq!(view.xquat[3], 0.0, epsilon = 1e-9);
        // Stride must still be correct
        assert_eq!(view.xmat.len(), 9);
        assert_eq!(view.cinert.len(), 10);
    }

    /// Verifies mutable force-cast view roundtrip for body xfrc_applied.
    #[test]
    fn test_force_cast_body_view_mut_roundtrip() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        let body_info = data.body("b_free").unwrap();
        let body_id = body_info.id;

        // Write via view_mut
        body_info.view_mut(&mut data).xfrc_applied.copy_from_slice(&[10.0, 20.0, 30.0, 40.0, 50.0, 60.0]);

        // Read back via view
        let view = body_info.view(&data);
        assert_eq!(&view.xfrc_applied[..], &[10.0, 20.0, 30.0, 40.0, 50.0, 60.0]);

        // Read back via flat slice
        assert_eq!(data.xfrc_applied()[body_id], [10.0, 20.0, 30.0, 40.0, 50.0, 60.0]);

        // Read back via FFI
        for j in 0..6 {
            let ffi_val = unsafe { *data.ffi().xfrc_applied.add(body_id * 6 + j) };
            assert_eq!(ffi_val, ((j + 1) * 10) as f64);
        }
    }

    /// Verifies [force]-cast camera/light/geom/site xpos+xmat grouping in data.
    #[test]
    fn test_force_cast_geom_site_cam_light_data() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        // Geom xpos: [MjtNum; 3], xmat: [MjtNum; 9]
        let ngeom = model.ffi().ngeom as usize;
        assert_eq!(data.geom_xpos().len(), ngeom);
        assert_eq!(data.geom_xmat().len(), ngeom);
        for i in 0..ngeom {
            for j in 0..3 {
                assert_eq!(data.geom_xpos()[i][j],
                    unsafe { *data.ffi().geom_xpos.add(i * 3 + j) });
            }
            for j in 0..9 {
                assert_eq!(data.geom_xmat()[i][j],
                    unsafe { *data.ffi().geom_xmat.add(i * 9 + j) });
            }
        }

        // Site xpos: [MjtNum; 3], xmat: [MjtNum; 9]
        let nsite = model.ffi().nsite as usize;
        assert_eq!(data.site_xpos().len(), nsite);
        assert_eq!(data.site_xmat().len(), nsite);
        for i in 0..nsite {
            for j in 0..3 {
                assert_eq!(data.site_xpos()[i][j],
                    unsafe { *data.ffi().site_xpos.add(i * 3 + j) });
            }
        }

        // Cam xpos: [MjtNum; 3], xmat: [MjtNum; 9]
        let ncam = model.ffi().ncam as usize;
        assert_eq!(data.cam_xpos().len(), ncam);
        assert_eq!(data.cam_xmat().len(), ncam);

        // Light xpos: [MjtNum; 3], xdir: [MjtNum; 3]
        let nlight = model.ffi().nlight as usize;
        assert_eq!(data.light_xpos().len(), nlight);
        assert_eq!(data.light_xdir().len(), nlight);
    }

    /// Verifies [force]-cast for joint anchor/axis: xanchor (&[[MjtNum; 3]]), xaxis (&[[MjtNum; 3]]).
    #[test]
    fn test_force_cast_joint_anchor_axis() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let njnt = model.ffi().njnt as usize;
        let xanchor = data.xanchor();
        let xaxis = data.xaxis();

        assert_eq!(xanchor.len(), njnt);
        assert_eq!(xaxis.len(), njnt);

        for i in 0..njnt {
            for j in 0..3 {
                assert_eq!(xanchor[i][j], unsafe { *data.ffi().xanchor.add(i * 3 + j) });
                assert_eq!(xaxis[i][j], unsafe { *data.ffi().xaxis.add(i * 3 + j) });
            }
        }
    }

    /// Verifies [force]-cast for cdof (&[[MjtNum; 6]]) and cdof_dot (&[[MjtNum; 6]]).
    #[test]
    fn test_force_cast_cdof_6_element() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nv = model.ffi().nv as usize;
        let cdof = data.cdof();
        let cdof_dot = data.cdof_dot();

        assert_eq!(cdof.len(), nv);
        assert_eq!(cdof_dot.len(), nv);

        for i in 0..nv {
            for j in 0..6 {
                assert_eq!(cdof[i][j], unsafe { *data.ffi().cdof.add(i * 6 + j) });
                assert_eq!(cdof_dot[i][j], unsafe { *data.ffi().cdof_dot.add(i * 6 + j) });
            }
        }
    }

    /// Verifies [force]-cast for efc_KBIP (&[[MjtNum; 4]]).
    /// Requires contacts to produce constraint data.
    #[test]
    fn test_force_cast_efc_kbip_4_element() {
        // Use the main MODEL which has balls falling onto a floor -> contacts
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        // Step a few times to generate contacts
        for _ in 0..10 {
            data.step();
        }

        let nefc = data.ffi().nefc as usize;
        if nefc > 0 {
            // SAFETY: step() ran the full pipeline, which fills efc_KBIP.
            let efc_kbip = unsafe { data.efc_kbip() };
            assert_eq!(efc_kbip.len(), nefc);
            for i in 0..nefc {
                for j in 0..4 {
                    assert_eq!(efc_kbip[i][j], unsafe { *data.ffi().efc_KBIP.add(i * 4 + j) });
                }
            }
        }
    }

    /// Verifies [force]-cast enum: efc_type (*mut i32 -> *mut MjtConstraint).
    #[test]
    fn test_force_cast_efc_type_enum() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        for _ in 0..10 {
            data.step();
        }

        let nefc = data.ffi().nefc as usize;
        if nefc > 0 {
            let efc_type = data.efc_type();
            assert_eq!(efc_type.len(), nefc);

            for i in 0..nefc {
                let raw_i32 = unsafe { *data.ffi().efc_type.add(i) };
                let expected: MjtConstraint = unsafe { crate::util::force_cast(raw_i32) };
                assert_eq!(efc_type[i], expected,
                    "efc_type[{}]: got {:?}, expected {:?} (raw={})", i, efc_type[i], expected, raw_i32);
            }
        }
    }

    /// Verifies [force]-cast enum: body_awake (*mut i32 -> *mut MjtSleepState).
    #[test]
    fn test_force_cast_body_awake_enum() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;
        let body_awake = data.body_awake();
        assert_eq!(body_awake.len(), nbody);

        for i in 0..nbody {
            let raw_i32 = unsafe { *data.ffi().body_awake.add(i) };
            let expected: MjtSleepState = unsafe { crate::util::force_cast(raw_i32) };
            assert_eq!(body_awake[i], expected,
                "body_awake[{}] mismatch", i);
        }
    }

    /// Verifies that the bvh_active bool slice matches the raw FFI pointer values.
    #[test]
    fn test_force_cast_bvh_active_bool() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        // Step to populate bvh
        data.step();

        let nbvh = model.ffi().nbvh as usize;
        let bvh_active = data.bvh_active();
        assert_eq!(bvh_active.len(), nbvh);

        for i in 0..nbvh {
            let raw_bool = unsafe { *data.ffi().bvh_active.add(i) };
            assert_eq!(bvh_active[i], raw_bool);
        }
    }

    /// Verifies [force]-cast for wrap_obj (&[[i32; 2]]) and wrap_xpos (&[[MjtNum; 6]]).
    #[test]
    fn test_force_cast_wrap_arrays() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nwrap = model.ffi().nwrap as usize;
        let wrap_obj = data.wrap_obj();
        let wrap_xpos = data.wrap_xpos();

        assert_eq!(wrap_obj.len(), nwrap);
        assert_eq!(wrap_xpos.len(), nwrap);

        for i in 0..nwrap {
            for j in 0..2 {
                assert_eq!(wrap_obj[i][j], unsafe { *data.ffi().wrap_obj.add(i * 2 + j) });
            }
            for j in 0..6 {
                assert_eq!(wrap_xpos[i][j], unsafe { *data.ffi().wrap_xpos.add(i * 6 + j) });
            }
        }
    }

    /// In a model with no flexes, the flex arrays return empty slices.
    #[test]
    fn test_force_cast_flex_empty_slices() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let data = model.make_data();

        // Model has no flexes, so these should be empty
        assert!(data.flexvert_xpos().is_empty(), "no flex -> empty flexvert_xpos");
        assert!(data.flexelem_aabb().is_empty(), "no flex -> empty flexelem_aabb");
        assert!(data.flexedge_j().is_empty(), "no flex -> empty flexedge_J");
        assert!(data.flexedge_length().is_empty(), "no flex -> empty flexedge_length");
    }

    /// Verifies [force]-cast for bvh_aabb_dyn (&[[MjtNum; 6]]).
    #[test]
    fn test_force_cast_bvh_aabb_dyn() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbvhdyn = model.ffi().nbvhdynamic as usize;
        let aabb_dyn = data.bvh_aabb_dyn();
        assert_eq!(aabb_dyn.len(), nbvhdyn);

        for i in 0..nbvhdyn {
            for j in 0..6 {
                assert_eq!(aabb_dyn[i][j], unsafe { *data.ffi().bvh_aabb_dyn.add(i * 6 + j) });
            }
        }
    }

    /// Verifies [force]-cast for subtree arrays: subtree_com, subtree_linvel, subtree_angmom
    /// all with stride 3.
    #[test]
    fn test_force_cast_subtree_3_element() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;

        let subtree_com = data.subtree_com();
        let subtree_linvel = data.subtree_linvel();
        let subtree_angmom = data.subtree_angmom();

        assert_eq!(subtree_com.len(), nbody);
        assert_eq!(subtree_linvel.len(), nbody);
        assert_eq!(subtree_angmom.len(), nbody);

        for i in 0..nbody {
            for j in 0..3 {
                assert_eq!(subtree_com[i][j], unsafe { *data.ffi().subtree_com.add(i * 3 + j) });
            }
        }
    }

    /// Verifies [force]-cast consistency: body view xfrc_applied matches flat slice.
    /// This catches any stride/offset mismatch between view_creator! and array_slice_dyn!.
    #[test]
    fn test_force_cast_view_vs_flat_slice_consistency() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        // Check every named body: view xpos must equal flat xpos slice
        let body_names = ["world", "b_free", "b_slide", "b_hinge", "mocap_body"];
        for name in &body_names {
            let info = data.body(name).unwrap();
            let id = info.id;
            let view = info.view(&data);
            let flat = data.xpos();

            for j in 0..3 {
                assert_eq!(view.xpos[j], flat[id][j],
                    "body {} xpos[{}]: view={} flat={}", id, j, view.xpos[j], flat[id][j]);
            }

            for j in 0..4 {
                assert_eq!(view.xquat[j], data.xquat()[id][j],
                    "body {} xquat[{}] mismatch", id, j);
            }

            for j in 0..10 {
                assert_eq!(view.cinert[j], data.cinert()[id][j],
                    "body {} cinert[{}] mismatch", id, j);
            }
        }
    }

    /// Verifies [force]-cast for the cacc/cfrc_int/cfrc_ext body arrays (stride 6).
    #[test]
    fn test_force_cast_body_cfrc_arrays() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;
        let cacc = data.cacc();
        let cfrc_int = data.cfrc_int();
        let cfrc_ext = data.cfrc_ext();

        assert_eq!(cacc.len(), nbody);
        assert_eq!(cfrc_int.len(), nbody);
        assert_eq!(cfrc_ext.len(), nbody);

        for i in 0..nbody {
            for j in 0..6 {
                assert_eq!(cacc[i][j], unsafe { *data.ffi().cacc.add(i * 6 + j) });
                assert_eq!(cfrc_int[i][j], unsafe { *data.ffi().cfrc_int.add(i * 6 + j) });
                assert_eq!(cfrc_ext[i][j], unsafe { *data.ffi().cfrc_ext.add(i * 6 + j) });
            }
        }
    }

    /// Verifies [force]-cast for crb (&[[MjtNum; 10]]).
    #[test]
    fn test_force_cast_crb_10_element() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;
        let crb = data.crb();
        assert_eq!(crb.len(), nbody);

        for i in 0..nbody {
            for j in 0..10 {
                assert_eq!(crb[i][j], unsafe { *data.ffi().crb.add(i * 10 + j) });
            }
        }
    }

    /// Minimal model test: a model with zero equalities, zero tendons, zero actuators
    /// should produce empty slices for all force-cast fields that depend on those counts.
    #[test]
    fn test_force_cast_empty_model_edge_case() {
        let xml = "<mujoco><worldbody><body><joint type='free'/><geom size='0.1'/></body></worldbody></mujoco>";
        let model = MjModel::from_xml_string(xml).unwrap();
        let data = model.make_data();

        assert_eq!(model.ffi().neq, 0);
        assert_eq!(model.ffi().nmocap, 0);
        assert_eq!(model.ffi().ntendon, 0);

        // Empty force-cast slices
        assert!(data.eq_active().is_empty());
        assert!(data.mocap_pos().is_empty());
        assert!(data.mocap_quat().is_empty());
        assert!(data.wrap_obj().is_empty());
        assert!(data.wrap_xpos().is_empty());
        assert!(data.ten_j().is_empty());
        assert!(model.ten_j_colind().is_empty());
        assert!(model.ten_j_rownnz().is_empty());
        assert!(model.ten_j_rowadr().is_empty());
        assert_eq!(model.ffi().nJten, 0);

        // But body arrays should still work (nbody >= 1 always: world body)
        let nbody = model.ffi().nbody as usize;
        assert!(nbody >= 2); // world + one body
        assert_eq!(data.xpos().len(), nbody);
        assert_eq!(data.xquat().len(), nbody);
        assert_eq!(data.cinert().len(), nbody);
    }

    /// Sparse ten_J and model sparsity fields cross-validated against raw FFI pointers.
    #[test]
    fn test_sparse_ten_j() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let ntendon = model.ffi().ntendon as usize;
        let njten = model.ffi().nJten as usize;
        assert!(ntendon > 0);
        assert!(njten > 0);

        let ten_j = data.ten_j();
        let ten_j_colind = model.ten_j_colind();
        assert_eq!(ten_j.len(), njten);
        assert_eq!(ten_j_colind.len(), njten);
        assert_eq!(model.ten_j_rownnz().len(), ntendon);
        assert_eq!(model.ten_j_rowadr().len(), ntendon);

        for i in 0..njten {
            assert_eq!(ten_j[i], unsafe { *data.ffi().ten_J.add(i) });
            assert_eq!(ten_j_colind[i], unsafe { *model.ffi().ten_J_colind.add(i) });
        }
    }

    /// Checks sparse ten_J against `dir^T * (J_s2 - J_s1)` from jac_site at the
    /// default pose and after 50 gravity steps. Both flat and view APIs are tested.
    #[test]
    fn test_ten_j_vs_jac_site() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        let nv = model.nv() as usize;

        let s1_id = model.name_to_id(MjtObjBase::mjOBJ_SITE, "s1").unwrap();
        let s2_id = model.name_to_id(MjtObjBase::mjOBJ_SITE, "s2").unwrap();

        for config in 0..2 {
            if config == 0 {
                data.forward();
            } else {
                for _ in 0..50 { data.step(); }
            }

            let ten_j = data.ten_j();
            let rownnz = model.ten_j_rownnz();
            let rowadr = model.ten_j_rowadr();
            let colind = model.ten_j_colind();

            let (jacp_s1, _) = data.jac_site(true, false, s1_id);
            let (jacp_s2, _) = data.jac_site(true, false, s2_id);

            let p1 = data.site_xpos()[s1_id];
            let p2 = data.site_xpos()[s2_id];
            let diff = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
            let length = (diff[0] * diff[0] + diff[1] * diff[1] + diff[2] * diff[2]).sqrt();
            assert!(length > 1e-10);
            let dir = [diff[0] / length, diff[1] / length, diff[2] / length];

            // J_ten[j] = sum_k dir[k] * (J_s2[k,j] - J_s1[k,j])
            let mut expected = vec![0.0 as MjtNum; nv];
            for j in 0..nv {
                for k in 0..3 {
                    expected[j] += dir[k] * (jacp_s2[k * nv + j] - jacp_s1[k * nv + j]);
                }
            }

            // Sparse -> dense
            let nnz = rownnz[0] as usize;
            let adr = rowadr[0] as usize;
            assert!(nnz > 0);
            let mut actual = vec![0.0 as MjtNum; nv];
            for k in 0..nnz {
                actual[colind[adr + k] as usize] = ten_j[adr + k];
            }

            let max_abs = actual.iter().map(|v| v.abs()).fold(0.0f64, f64::max);
            assert!(max_abs > 0.1, "config {config}: max |J| = {max_abs}");
            for j in 0..nv {
                assert_relative_eq!(actual[j], expected[j], epsilon = 1e-10);
            }

            // Same check via view API
            let ten_view = data.tendon("ten1").unwrap().view(&data);
            let model_view = model.tendon("ten1").unwrap().view(&model);
            let view_nnz = model_view.J_rownnz[0] as usize;
            let mut view_dense = vec![0.0 as MjtNum; nv];
            for k in 0..view_nnz {
                view_dense[model_view.J_colind[k] as usize] = ten_view.J[k];
            }
            for j in 0..nv {
                assert_relative_eq!(view_dense[j], expected[j], epsilon = 1e-10);
            }

            // Tendon length: view == flat == Euclidean distance
            let ten_info = data.tendon("ten1").unwrap();
            assert_relative_eq!(ten_view.length[0], data.ten_length()[ten_info.id], epsilon = 1e-15);
            assert_relative_eq!(ten_view.length[0], length, epsilon = 1e-10);
        }
    }

    /// The capstan and the plastic slices of a tendon view must select the values of that tendon,
    /// and the plastic slice of a joint view must have the length of its position.
    #[test]
    fn test_capstan_and_plastic_views() {
        const XML: &str = "<mujoco><option integrator='discrete'/><worldbody>
            <flexcomp name='cable' type='grid' dim='1' count='6 1 1' spacing='.05 .05 .05' radius='.01'
                      pos='0 5 0' mass='.1'>
              <contact ipc='true' selfcollide='none'/><elasticity young='1e5' yield='.01'/>
            </flexcomp>
            <geom name='post' type='cylinder' size='.1 .5' euler='90 0 0' contype='0' conaffinity='0'/>
            <site name='anchor' pos='-.1 0 -1'/><site name='over' pos='0 0 .5'/>
            <body name='load' pos='.1 0 -1'>
              <joint name='slide' type='slide' axis='0 0 1'/>
              <geom size='.05' mass='1'/><site name='tip'/>
              <body pos='1 0 0'>
                <joint name='ball' type='ball' stiffness='1' springyield='1'/><geom size='.05' mass='1'/>
                <body pos='1 0 0'>
                  <joint name='hinge' stiffness='1' springyield='1' springref='30'/>
                  <geom size='.05' mass='1' pos='.1 0 0'/>
                </body>
              </body>
            </body>
          </worldbody>
          <tendon>
            <spatial name='plain'><site site='anchor'/><site site='tip'/></spatial>
            <spatial name='brake' stiffness='1'>
              <site site='anchor'/><geom geom='post' sidesite='over' capstan='.2'/><site site='tip'/>
            </spatial>
            <spatial name='rope' stiffness='1'>
              <site site='anchor'/><geom geom='post' sidesite='over' capstan='.3'/><site site='tip'/>
            </spatial>
            <spatial name='wire' stiffness='1' springyield='1' springlength='.25'>
              <site site='anchor'/><site site='tip'/>
            </spatial>
          </tendon></mujoco>";
        let model = MjModel::from_xml_string(XML).unwrap();
        let mut data = MjData::new(&model);
        data.forward();

        // The rope covers half of the post, so its capstan exponent is mu * pi.
        let rope = data.tendon("rope").unwrap();
        let view = rope.view(&data);
        let beta = view.cap_beta.unwrap();
        assert_eq!(beta.len(), 1);
        assert_relative_eq!(beta[0], 0.3 * std::f64::consts::PI, epsilon = 1e-6);
        assert_eq!(view.cap_weight.unwrap().len(), 1);
        assert!(view.plastic.is_none());

        let wire = data.tendon("wire").unwrap();
        let view = wire.view(&data);
        assert_eq!(view.plastic.unwrap()[..], [0.25, 0.25]);
        assert!(view.cap_beta.is_none() && view.cap_weight.is_none() && view.Jslip.is_none());

        let plastic = |name| {
            let info = data.joint(name).unwrap();
            info.view(&data).plastic.map(|value| value.to_vec())
        };
        assert_eq!(plastic("slide"), None);
        assert_eq!(plastic("ball").unwrap(), [1.0, 0.0, 0.0, 0.0]);
        let hinge = plastic("hinge").unwrap();
        assert_eq!(hinge.len(), 1);
        assert_relative_eq!(hinge[0], 30_f64.to_radians(), epsilon = 1e-12);
    }

    /// Tendon data view's J matches the flat ten_j() sparse array; model view's
    /// J_rownnz/J_rowadr/J_colind match their flat counterparts.
    #[test]
    fn test_tendon_view_j_fields() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let flat_j = data.ten_j();
        let flat_rownnz = model.ten_j_rownnz();
        let flat_rowadr = model.ten_j_rowadr();
        let flat_colind = model.ten_j_colind();

        let ten_info = data.tendon("ten1").unwrap();
        let ten_view = ten_info.view(&data);
        let nnz = flat_rownnz[ten_info.id] as usize;
        let adr = flat_rowadr[ten_info.id] as usize;
        assert_eq!(ten_view.J.len(), nnz);

        let mut any_nonzero = false;
        for k in 0..nnz {
            assert_eq!(ten_view.J[k], flat_j[adr + k]);
            any_nonzero |= ten_view.J[k].abs() > 1e-12;
        }
        assert!(any_nonzero);

        let model_info = model.tendon("ten1").unwrap();
        let model_view = model_info.view(&model);
        assert_eq!(model_view.J_rownnz[0], flat_rownnz[model_info.id]);
        assert_eq!(model_view.J_rowadr[0], flat_rowadr[model_info.id]);
        assert_eq!(model_view.J_colind.len(), nnz);
        for k in 0..nnz {
            assert_eq!(model_view.J_colind[k], flat_colind[adr + k]);
        }
    }

    /// Read-only fields in mutable tendon views can only be mutated via explicit unsafe API.
    #[test]
    fn test_tendon_data_view_ro_field_unsafe_mutation_api() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let tendon_info = data.tendon("ten1").unwrap();
        let tendon_id = tendon_info.id;
        let original;

        {
            let tendon_view = tendon_info.view(&data);
            assert!(!tendon_view.wrapadr.is_empty(), "expected non-empty tendon wrapadr for FORCE_MODEL::ten1");
            original = tendon_view.wrapadr[0];
        }

        let temporary = if original == i32::MAX { i32::MIN } else { original + 1 };
        assert_ne!(temporary, original);

        // SAFETY: This intentionally exercises the explicit unsafe mutation
        // entrypoint and validates the write via independent flat accessors.
        {
            let mut tendon_view_mut = tendon_info.view_mut(&mut data);
            unsafe {
                tendon_view_mut.wrapadr.as_mut_slice()[0] = temporary;
            }
        }
        assert_eq!(data.ten_wrapadr()[tendon_id], temporary);

        // SAFETY: Restore original value before any further simulation use.
        {
            let mut tendon_view_mut = tendon_info.view_mut(&mut data);
            unsafe {
                tendon_view_mut.wrapadr.as_mut_slice()[0] = original;
            }
        }

        assert_eq!(data.ten_wrapadr()[tendon_id], original);
    }

    /// Checks `ten_velocity == J_ten @ qvel` with several qvel patterns across
    /// evolving simulation states, via both flat and view APIs.
    #[test]
    fn test_ten_j_velocity_transform() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        let ntendon = model.ntendon() as usize;
        assert!(ntendon > 0);

        // nv=8 in FORCE_MODEL: free(6) + slide(1) + hinge(1)
        let qvel_patterns: &[&[MjtNum]] = &[
            &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.5, -0.7],
            &[0.1, -0.2, 0.3, 0.5, -0.1, 0.4, 0.0, 0.0],
            &[0.5, 0.0, -0.3, 0.0, 0.0, 0.0, 2.0, 1.0],
        ];

        for (round, &qv) in qvel_patterns.iter().enumerate() {
            if round == 0 {
                data.forward();
            } else {
                for _ in 0..20 { data.step(); }
            }

            data.qvel_mut().copy_from_slice(qv);
            data.forward();

            let ten_j = data.ten_j();
            let rownnz = model.ten_j_rownnz();
            let rowadr = model.ten_j_rowadr();
            let colind = model.ten_j_colind();
            let qvel = data.qvel();
            let ten_vel = data.ten_velocity();

            for t in 0..ntendon {
                let nnz = rownnz[t] as usize;
                let adr = rowadr[t] as usize;
                let dot: MjtNum = (0..nnz)
                    .map(|k| ten_j[adr + k] * qvel[colind[adr + k] as usize])
                    .sum();
                assert_relative_eq!(dot, ten_vel[t], epsilon = 1e-10);
            }

            // Same identity through the view API
            let ten_view = data.tendon("ten1").unwrap().view(&data);
            let model_view = model.tendon("ten1").unwrap().view(&model);
            let view_nnz = model_view.J_rownnz[0] as usize;
            let view_dot: MjtNum = (0..view_nnz)
                .map(|k| ten_view.J[k] * qvel[model_view.J_colind[k] as usize])
                .sum();
            assert_relative_eq!(view_dot, ten_view.velocity[0], epsilon = 1e-10);

            let ten_info = data.tendon("ten1").unwrap();
            assert_relative_eq!(ten_view.velocity[0], ten_vel[ten_info.id], epsilon = 1e-10);
        }

        let max_vel = data.ten_velocity().iter().map(|v| v.abs()).fold(0.0f64, f64::max);
        assert!(max_vel > 0.1, "max |ten_velocity| = {max_vel}");
    }

    /// Slide (x) + hinge (y) with the hinge site offset from the rotation axis so
    /// both DOFs contribute non-trivially. nv = 2, s1 at origin, s2 at (1,0,3).
    const TENDON_JAC_MODEL: &str = "
<mujoco>
  <worldbody>
    <body name='b1'>
      <joint name='j_slide' type='slide' axis='1 0 0'/>
      <geom type='sphere' size='0.1' mass='1'/>
      <site name='s1' pos='0 0 0'/>
    </body>
    <body name='b2' pos='0 0 3'>
      <joint name='j_hinge' type='hinge' axis='0 1 0'/>
      <geom type='sphere' size='0.1' mass='1'/>
      <site name='s2' pos='1 0 0'/>
    </body>
  </worldbody>
  <tendon>
    <spatial name='ten1'>
      <site site='s1'/>
      <site site='s2'/>
    </spatial>
  </tendon>
</mujoco>";

    /// Analytical tendon Jacobian verification at three joint-space configurations,
    /// testing per-DOF and combined velocity transforms via both flat and view APIs.
    #[test]
    fn test_ten_j_numerical_correctness() {
        let model = MjModel::from_xml_string(TENDON_JAC_MODEL).unwrap();
        let mut data = model.make_data();
        let nv = model.nv() as usize;
        assert_eq!(nv, 2);

        let s1_id = model.name_to_id(MjtObjBase::mjOBJ_SITE, "s1").unwrap();
        let s2_id = model.name_to_id(MjtObjBase::mjOBJ_SITE, "s2").unwrap();

        let to_dense = |data: &MjData<_>, model: &MjModel| -> Vec<MjtNum> {
            let ten_j = data.ten_j();
            let nnz = model.ten_j_rownnz()[0] as usize;
            let adr = model.ten_j_rowadr()[0] as usize;
            let colind = model.ten_j_colind();
            let mut dense = vec![0.0 as MjtNum; nv];
            for k in 0..nnz {
                dense[colind[adr + k] as usize] = ten_j[adr + k];
            }
            dense
        };

        let to_dense_view = |data: &MjData<_>, model: &MjModel| -> Vec<MjtNum> {
            let ten_view = data.tendon("ten1").unwrap().view(data);
            let model_view = model.tendon("ten1").unwrap().view(model);
            let view_nnz = model_view.J_rownnz[0] as usize;
            let mut dense = vec![0.0 as MjtNum; nv];
            for k in 0..view_nnz {
                dense[model_view.J_colind[k] as usize] = ten_view.J[k];
            }
            dense
        };

        // J_ten[j] = dir . (J_s2[:,j] - J_s1[:,j])
        let from_jac_site = |data: &MjData<_>| -> Vec<MjtNum> {
            let p1 = data.site_xpos()[s1_id];
            let p2 = data.site_xpos()[s2_id];
            let d = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
            let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            let dir = [d[0] / len, d[1] / len, d[2] / len];
            let (jp1, _) = data.jac_site(true, false, s1_id);
            let (jp2, _) = data.jac_site(true, false, s2_id);
            let mut expected = vec![0.0 as MjtNum; nv];
            for j in 0..nv {
                let mut v: MjtNum = 0.0;
                for k in 0..3 {
                    v += dir[k] * (jp2[k * nv + j] - jp1[k * nv + j]);
                }
                expected[j] = v;
            }
            expected
        };

        let check_j = |data: &MjData<_>, expected: &[MjtNum; 2]| {
            let dense = to_dense(data, &model);
            let dense_v = to_dense_view(data, &model);
            let from_jac = from_jac_site(data);
            for j in 0..nv {
                assert_relative_eq!(dense[j], expected[j], epsilon = 1e-10);
                assert_relative_eq!(dense_v[j], expected[j], epsilon = 1e-10);
                assert_relative_eq!(from_jac[j], expected[j], epsilon = 1e-10);
            }
        };

        let check_vel = |data: &MjData<_>, expected: MjtNum| {
            assert_relative_eq!(data.ten_velocity()[0], expected, epsilon = 1e-10);
            let v = data.tendon("ten1").unwrap().view(data);
            assert_relative_eq!(v.velocity[0], expected, epsilon = 1e-10);
        };

        // Default config: s1=(0,0,0), s2=(1,0,3), dir=(1,0,3)/sqrt(10)
        // Slide (x): J[0] = dir.(-1,0,0) = -1/sqrt(10)
        // Hinge (y at pivot (0,0,3)): r=(1,0,0), omega x r = (0,0,-1), J[1] = -3/sqrt(10)
        data.forward();
        let sqrt10 = 10.0f64.sqrt();
        check_j(&data, &[-1.0 / sqrt10, -3.0 / sqrt10]);

        data.qvel_mut().copy_from_slice(&[1.0, 0.0]);
        data.forward();
        check_vel(&data, -1.0 / sqrt10);

        data.qvel_mut().copy_from_slice(&[0.0, 1.0]);
        data.forward();
        check_vel(&data, -3.0 / sqrt10);

        // qvel=(2,-0.5) -> vel = -2/sqrt10 + 1.5/sqrt10 = -0.5/sqrt10
        data.qvel_mut().copy_from_slice(&[2.0, -0.5]);
        data.forward();
        check_vel(&data, -0.5 / sqrt10);

        // Hinge at pi/4: s2 = (cos, 0, 3-sin), r = (cos, 0, -sin)
        // omega x r = (0,1,0) x (cos,0,-sin) = (-sin, 0, -cos)
        let a = std::f64::consts::FRAC_PI_4;
        let (c, s) = (a.cos(), a.sin());
        data.qpos_mut()[1] = a;
        data.qvel_mut().copy_from_slice(&[0.0; 2]);
        data.forward();

        let len2 = (c * c + (3.0 - s) * (3.0 - s)).sqrt();
        let dir2 = [c / len2, 0.0, (3.0 - s) / len2];
        let j_slide = -dir2[0];
        let j_hinge = dir2[0] * (-s) + dir2[2] * (-c);
        check_j(&data, &[j_slide, j_hinge]);
        assert!(j_slide.abs() > 0.05);
        assert!(j_hinge.abs() > 0.05);

        data.qvel_mut().copy_from_slice(&[1.0, 0.0]);
        data.forward();
        check_vel(&data, j_slide);

        data.qvel_mut().copy_from_slice(&[0.0, 1.0]);
        data.forward();
        check_vel(&data, j_hinge);

        data.qvel_mut().copy_from_slice(&[-1.0, 3.0]);
        data.forward();
        check_vel(&data, -j_slide + 3.0 * j_hinge);

        // Hinge at -pi/3 + slide at 0.5: s1=(0.5,0,0),
        // s2=(cos(-pi/3), 0, 3-sin(-pi/3)), r=(c3, 0, -s3)
        let a3 = -std::f64::consts::FRAC_PI_3;
        let (c3, s3) = (a3.cos(), a3.sin());
        data.qpos_mut().copy_from_slice(&[0.5, a3]);
        data.qvel_mut().copy_from_slice(&[0.0; 2]);
        data.forward();

        let dx3 = c3 - 0.5;
        let dz3 = 3.0 - s3;
        let len3 = (dx3 * dx3 + dz3 * dz3).sqrt();
        let dir3 = [dx3 / len3, 0.0, dz3 / len3];
        let j_slide3 = -dir3[0];
        let j_hinge3 = dir3[0] * (-s3) + dir3[2] * (-c3);
        check_j(&data, &[j_slide3, j_hinge3]);

        data.qvel_mut().copy_from_slice(&[1.7, -2.3]);
        data.forward();
        check_vel(&data, j_slide3 * 1.7 + j_hinge3 * (-2.3));
    }

    /// Verifies [force]-cast for iefc_type and iefc_state (island-reordered constraint arrays).
    #[test]
    fn test_force_cast_island_efc_enums() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        for _ in 0..10 {
            data.step();
        }

        let nefc = data.ffi().nefc as usize;
        if nefc > 0 {
            let iefc_type = data.iefc_type();
            // SAFETY: the loop above ran the solver, so the arena arrays hold computed values.
            let iefc_state = unsafe { data.iefc_state() };

            assert_eq!(iefc_type.len(), nefc);
            assert_eq!(iefc_state.len(), nefc);

            for i in 0..nefc {
                let raw_type = unsafe { *data.ffi().iefc_type.add(i) };
                let raw_state = unsafe { *data.ffi().iefc_state.add(i) };
                let expected_type: MjtConstraint = unsafe { crate::util::force_cast(raw_type) };
                let expected_state: MjtConstraintState = unsafe { crate::util::force_cast(raw_state) };
                assert_eq!(iefc_type[i], expected_type);
                assert_eq!(iefc_state[i], expected_state);
            }
        }
    }

    /// Verifies [force]-cast non-aliasing: adjacent bodies' xpos slices must not overlap.
    #[test]
    fn test_force_cast_non_aliasing_adjacent_bodies() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let b_free = data.body("b_free").unwrap();
        let b_slide = data.body("b_slide").unwrap();

        let v_free = b_free.view(&data);
        let v_slide = b_slide.view(&data);

        // Pointers must differ
        assert_ne!(v_free.xpos.as_ptr(), v_slide.xpos.as_ptr(),
            "adjacent bodies must have non-overlapping xpos");
        assert_ne!(v_free.cinert.as_ptr(), v_slide.cinert.as_ptr(),
            "adjacent bodies must have non-overlapping cinert");
        assert_ne!(v_free.cvel.as_ptr(), v_slide.cvel.as_ptr(),
            "adjacent bodies must have non-overlapping cvel");

        // Pointer difference must equal exactly one stride
        let xpos_diff = unsafe { v_slide.xpos.as_ptr().offset_from(v_free.xpos.as_ptr()) };
        let id_diff = b_slide.id as isize - b_free.id as isize;
        assert_eq!(xpos_diff, id_diff * 3, "xpos pointer gap must be stride*id_diff = 3*{}", id_diff);

        let cinert_diff = unsafe { v_slide.cinert.as_ptr().offset_from(v_free.cinert.as_ptr()) };
        assert_eq!(cinert_diff, id_diff * 10, "cinert pointer gap must be 10*{}", id_diff);
    }

    /**************************************************************************/
    // Multi-timestep force-cast divergence tests
    /**************************************************************************/

    /// Simulates multiple timesteps and verifies that force-cast xpos, qpos, qvel
    /// arrays diverge from initial state while remaining consistent with FFI.
    /// This exercises the force-cast pointer arithmetic across changing data.
    #[test]
    fn test_force_cast_multi_step_xpos_qpos_diverge() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;
        let nq = model.ffi().nq as usize;
        let nv = model.ffi().nv as usize;

        // Snapshot initial values
        let init_xpos: Vec<[MjtNum; 3]> = data.xpos().to_vec();
        let init_qpos: Vec<MjtNum> = data.qpos().to_vec();
        let init_qvel: Vec<MjtNum> = data.qvel().to_vec();

        assert_eq!(init_xpos.len(), nbody);
        assert_eq!(init_qpos.len(), nq);
        assert_eq!(init_qvel.len(), nv);

        // Step 100 times -- gravity should cause free body to fall
        for _ in 0..100 {
            data.step();
        }

        let post_xpos = data.xpos();
        let post_qpos = data.qpos();
        let post_qvel = data.qvel();

        assert_eq!(post_xpos.len(), nbody);
        assert_eq!(post_qpos.len(), nq);
        assert_eq!(post_qvel.len(), nv);

        // b_free should have fallen (z position decreased under gravity)
        let b_free = data.body("b_free").unwrap();
        assert!(post_xpos[b_free.id][2] < init_xpos[b_free.id][2],
            "free body should have fallen: init_z={}, post_z={}",
            init_xpos[b_free.id][2], post_xpos[b_free.id][2]);

        // qpos should differ from initial
        assert_ne!(post_qpos, &init_qpos[..], "qpos must change after 100 steps");

        // qvel should differ from zero (gravity accelerates bodies)
        let any_nonzero_vel = post_qvel.iter().any(|v| v.abs() > 1e-12);
        assert!(any_nonzero_vel, "qvel must have nonzero entries after gravity steps");

        // Cross-validate post-step xpos with FFI
        for i in 0..nbody {
            for j in 0..3 {
                assert_eq!(post_xpos[i][j], unsafe { *data.ffi().xpos.add(i * 3 + j) },
                    "xpos[{}][{}] FFI mismatch after stepping", i, j);
            }
        }

        // Cross-validate post-step qvel with FFI
        for i in 0..nv {
            assert_eq!(post_qvel[i], unsafe { *data.ffi().qvel.add(i) },
                "qvel[{}] FFI mismatch after stepping", i);
        }
    }

    /// Simulates with an actuator active and verifies that ctrl, qfrc_actuator and
    /// actuator_force reflect the control input after multiple steps.
    #[test]
    fn test_force_cast_multi_step_actuator_ctrl() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        // Apply control to the slide actuator
        data.ctrl_mut()[0] = 5.0;

        // Step a few times to let forces propagate
        for _ in 0..20 {
            data.step();
        }

        let nu = model.ffi().nu as usize;
        let ctrl = data.ctrl();
        assert_eq!(ctrl.len(), nu);
        assert_eq!(ctrl[0], 5.0);

        // actuator_force should be nonzero
        let nout = model.ffi().nout as usize;
        let act_force = data.actuator_force();
        assert_eq!(act_force.len(), nout);
        assert!(act_force[0].abs() > 1e-12,
            "actuator_force should be nonzero with ctrl=5.0, got {}", act_force[0]);

        // FFI cross-validation
        assert_eq!(act_force[0], unsafe { *data.ffi().actuator_force });

        // qfrc_actuator should be nonzero (force applied to joint)
        let nv = model.ffi().nv as usize;
        let qfrc = data.qfrc_actuator();
        assert_eq!(qfrc.len(), nv);
        let any_nonzero = qfrc.iter().any(|v| v.abs() > 1e-12);
        assert!(any_nonzero, "qfrc_actuator must reflect the actuator force");
    }

    /// Steps multiple times with gravity & contacts, then verifies the efc_type enum
    /// force-cast, the efc_state force-cast, and array groupings (efc_KBIP, contact xpos/frame)
    /// reflect the evolved simulation state and remain FFI-consistent.
    #[test]
    fn test_force_cast_multi_step_constraints_evolve() {
        // MODEL has many objects that create contacts
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let mut data = model.make_data();

        // Step enough for contacts to form and constraints to be generated
        for _ in 0..50 {
            data.step();
        }

        let nefc = data.ffi().nefc as usize;
        let ncon = data.ffi().ncon as usize;

        // With a rich model and 50 steps, we expect contacts
        // (not guaranteed in every model, but MODEL has spheres falling on a plane)
        if ncon > 0 {
            // Contact positions (xpos) should have changed
            let contacts = data.contact();
            assert_eq!(contacts.len(), ncon);
            for c in contacts {
                // Each contact's pos is a [f64; 3]
                let pos_nonzero = c.pos.iter().any(|v| v.abs() > 1e-12);
                assert!(pos_nonzero, "contact pos should be nonzero for an active contact");
            }
        }

        if nefc > 0 {
            let efc_type = data.efc_type();
            // SAFETY: the model was stepped above, so the solver wrote the arena arrays.
            let efc_state = unsafe { data.efc_state() };
            assert_eq!(efc_type.len(), nefc);
            assert_eq!(efc_state.len(), nefc);

            // FFI cross-validation post-step
            for i in 0..nefc {
                let raw_type = unsafe { *data.ffi().efc_type.add(i) };
                let raw_state = unsafe { *data.ffi().efc_state.add(i) };
                assert_eq!(efc_type[i], unsafe { crate::util::force_cast::<_, MjtConstraint>(raw_type) });
                assert_eq!(efc_state[i], unsafe { crate::util::force_cast::<_, MjtConstraintState>(raw_state) });
            }

            // efc_KBIP should be populated
            // SAFETY: The model was stepped above, so the full pipeline filled efc_KBIP.
            let kbip = unsafe { data.efc_kbip() };
            assert_eq!(kbip.len(), nefc);
            for i in 0..nefc {
                for j in 0..4 {
                    assert_eq!(kbip[i][j], unsafe { *data.ffi().efc_KBIP.add(i * 4 + j) });
                }
            }
        }
    }

    /// Runs many timesteps and verifies that body views (via info_with_view!)
    /// remain consistent with flat slice accessors at each step.
    /// This tests that force-cast pointers track the mutating mjData correctly.
    #[test]
    fn test_force_cast_view_consistency_across_steps() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        let body_names = ["world", "b_free", "b_slide", "b_hinge", "mocap_body"];

        for step_idx in 0..30 {
            data.step();

            let xpos_flat = data.xpos();
            let xquat_flat = data.xquat();
            let cvel_flat = data.cvel();
            let cinert_flat = data.cinert();

            for name in &body_names {
                let info = data.body(name).unwrap();
                let view = info.view(&data);
                let id = info.id;

                // xpos from view must match flat slice
                assert_eq!(&view.xpos[..], &xpos_flat[id][..],
                    "xpos mismatch at step {} body '{}'", step_idx, name);

                // xquat from view must match flat slice
                assert_eq!(&view.xquat[..], &xquat_flat[id][..],
                    "xquat mismatch at step {} body '{}'", step_idx, name);

                // cvel from view must match flat slice
                assert_eq!(&view.cvel[..], &cvel_flat[id][..],
                    "cvel mismatch at step {} body '{}'", step_idx, name);

                // cinert from view must match flat slice
                assert_eq!(&view.cinert[..], &cinert_flat[id][..],
                    "cinert mismatch at step {} body '{}'", step_idx, name);
            }
        }
    }

    /// Steps with applied external forces via force-cast mutable array, verifies
    /// that the force affects simulation state across multiple timesteps.
    #[test]
    fn test_force_cast_multi_step_xfrc_applied_effect() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        let b_free = data.body("b_free").unwrap();
        let b_free_id = b_free.id;

        // Baseline: step without applied force
        data.forward();
        let baseline_xpos = data.xpos()[b_free_id];

        // Reset and apply upward force to counteract gravity
        data.reset();
        // Apply a strong upward force: [fx, fy, fz, torque_x, torque_y, torque_z]
        data.xfrc_applied_mut()[b_free_id] = [0.0, 0.0, 100.0, 0.0, 0.0, 0.0];

        for _ in 0..50 {
            data.step();
        }

        let forced_xpos = data.xpos()[b_free_id];

        // With an upward force of 100N on a 1kg mass, z should increase
        assert!(forced_xpos[2] > baseline_xpos[2],
            "Upward force should raise body: baseline_z={}, forced_z={}",
            baseline_xpos[2], forced_xpos[2]);

        // FFI cross-validation at this point
        for j in 0..3 {
            assert_eq!(forced_xpos[j], unsafe { *data.ffi().xpos.add(b_free_id * 3 + j) });
        }

        // xfrc_applied should still hold our value
        assert_eq!(data.xfrc_applied()[b_free_id], [0.0, 0.0, 100.0, 0.0, 0.0, 0.0]);
    }

    /// Simulates, mutates mocap position mid-simulation via force-cast mutable array,
    /// and verifies the change is reflected in subsequent forward passes.
    #[test]
    fn test_force_cast_multi_step_mocap_mutation() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nmocap = model.ffi().nmocap as usize;
        assert!(nmocap > 0, "model should have at least one mocap body");

        // Check initial
        let init_pos = data.mocap_pos()[0];
        assert_eq!(init_pos, [10.0, 10.0, 10.0]);

        // Step a few times
        for _ in 0..10 {
            data.step();
        }

        // Mutate mocap position mid-simulation
        data.mocap_pos_mut()[0] = [20.0, 30.0, 40.0];
        data.forward();

        assert_eq!(data.mocap_pos()[0], [20.0, 30.0, 40.0]);
        // FFI cross-validation
        for j in 0..3 {
            assert_eq!(unsafe { *data.ffi().mocap_pos.add(j) }, [20.0, 30.0, 40.0][j]);
        }

        // Mutate again and step further
        data.mocap_pos_mut()[0] = [-5.0, -5.0, -5.0];
        for _ in 0..10 {
            data.step();
        }
        assert_eq!(data.mocap_pos()[0], [-5.0, -5.0, -5.0]);
    }

    /// Verifies that sensor data changes across multiple simulation steps.
    /// Exercises the sensordata flat slice after physics evolves.
    #[test]
    fn test_force_cast_multi_step_sensor_data_evolves() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        data.forward();
        let init_qpos: Vec<MjtNum> = data.qpos().to_vec();

        // Apply a downward force via force-cast xfrc_applied
        let b_slide = data.body("b_slide").unwrap();
        data.xfrc_applied_mut()[b_slide.id] = [0.0, 0.0, -50.0, 0.0, 0.0, 0.0];

        for _ in 0..100 {
            data.step();
        }

        // Positions should have evolved under applied force
        let post_qpos = data.qpos();
        assert_ne!(post_qpos, init_qpos.as_slice(),
            "qpos did not evolve after 100 steps with applied force");

        // Sensor FFI cross-validation
        let nsensordata = model.ffi().nsensordata as usize;
        let post_sensor = data.sensordata();
        assert_eq!(post_sensor.len(), nsensordata);
        for i in 0..nsensordata {
            assert_eq!(post_sensor[i], unsafe { *data.ffi().sensordata.add(i) },
                "sensordata[{}] FFI mismatch", i);
        }
    }

    /// Multi-step test with the eq_active bool slice: disable both equality
    /// constraints after a reset, verify dynamics change.
    #[test]
    fn test_force_cast_multi_step_eq_active_toggle() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        // Step with constraint active
        for _ in 0..20 {
            data.step();
        }
        let pos_with_eq = data.xpos().to_vec();

        // Reset, disable equality constraint, step again
        data.reset();
        data.eq_active_mut()[0] = false;
        data.eq_active_mut()[1] = false;

        for _ in 0..20 {
            data.step();
        }
        let pos_without_eq = data.xpos().to_vec();

        // The positions should differ since the constraints are disabled
        let b_slide = data.body("b_slide").unwrap();
        let diff: MjtNum = (0..3)
            .map(|j| (pos_with_eq[b_slide.id][j] - pos_without_eq[b_slide.id][j]).abs())
            .sum();

        // At least some difference expected from disabling the equality constraint
        // (may be subtle depending on model dynamics, but should not be zero)
        assert!(diff > 1e-15 || {
            // If b_slide didn't move much, check b_hinge (the other constrained body)
            let b_hinge = data.body("b_hinge").unwrap();
            (0..3)
                .map(|j| (pos_with_eq[b_hinge.id][j] - pos_without_eq[b_hinge.id][j]).abs())
                .sum::<MjtNum>() > 1e-15
        }, "disabling equality constraints should change positions");

        // FFI cross-validation for eq_active
        assert!(!data.eq_active()[0]);
        assert!(!data.eq_active()[1]);
        assert!(!unsafe { *data.ffi().eq_active });
        assert!(!unsafe { *data.ffi().eq_active.add(1) });
    }

    /// Runs step1() + step2() split stepping and verifies force-cast arrays
    /// remain consistent with FFI between sub-steps.
    #[test]
    fn test_force_cast_split_step_consistency() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        let nbody = model.ffi().nbody as usize;

        for _ in 0..15 {
            data.step1();

            // After step1: positions and velocities are computed
            let mid_xpos = data.xpos();
            assert_eq!(mid_xpos.len(), nbody);
            for i in 0..nbody {
                for j in 0..3 {
                    assert_eq!(mid_xpos[i][j], unsafe { *data.ffi().xpos.add(i * 3 + j) },
                        "xpos[{}][{}] FFI mismatch after step1", i, j);
                }
            }

            data.step2();

            // After step2: integration is complete
            let post_xpos = data.xpos();
            for i in 0..nbody {
                for j in 0..3 {
                    assert_eq!(post_xpos[i][j], unsafe { *data.ffi().xpos.add(i * 3 + j) },
                        "xpos[{}][{}] FFI mismatch after step2", i, j);
                }
            }
        }
    }

    /// Steps the simulation, copies state via state/set_state, steps further,
    /// and verifies force-cast arrays reflect the correct state at each point.
    #[test]
    fn test_force_cast_multi_step_state_save_restore() {
        use crate::wrappers::mj_data::MjtState;

        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        // Step 30 times
        for _ in 0..30 {
            data.step();
        }
        // Synchronize derived quantities (xpos, etc.) with current qpos
        data.forward();

        // Save state
        let saved_state = data.state(MjtState::mjSTATE_FULLPHYSICS as u32);
        let saved_xpos: Vec<[MjtNum; 3]> = data.xpos().to_vec();
        let saved_qpos: Vec<MjtNum> = data.qpos().to_vec();

        // Step 30 more times (state diverges)
        for _ in 0..30 {
            data.step();
        }
        let diverged_xpos: Vec<[MjtNum; 3]> = data.xpos().to_vec();
        assert_ne!(diverged_xpos, saved_xpos, "state should diverge after more steps");

        // Restore state
        data.set_state(&saved_state, MjtState::mjSTATE_FULLPHYSICS as u32).unwrap();
        data.forward();

        // Primary state (qpos) should be exactly restored
        let restored_qpos = data.qpos();
        for i in 0..saved_qpos.len() {
            assert_eq!(restored_qpos[i], saved_qpos[i],
                "qpos[{}] should match saved state after restore", i);
        }

        // Derived quantity (xpos) should be approximately restored
        // (forward() recomputes from scratch, minor floating-point differences possible)
        let restored_xpos = data.xpos();
        for i in 0..saved_xpos.len() {
            for j in 0..3 {
                assert!(
                    (restored_xpos[i][j] - saved_xpos[i][j]).abs() < 1e-10,
                    "xpos[{}][{}] should approximately match saved state: got {} vs {}",
                    i, j, restored_xpos[i][j], saved_xpos[i][j]
                );
            }
        }
    }

    /// Multi-step test that verifies kinematic quantities (xmat, xipos, ximat)
    /// change across steps and stay FFI-consistent via force-cast.
    #[test]
    fn test_force_cast_multi_step_kinematics_evolve() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();

        // Apply an off-center force to induce rotation on the free body.
        let b_free = data.body("b_free").unwrap();
        data.xfrc_applied_mut()[b_free.id] = [1.0, 0.0, 0.0, 0.0, 0.5, 0.0];
        data.forward();

        let nbody = model.ffi().nbody as usize;
        let init_xmat: Vec<[MjtNum; 9]> = data.xmat().to_vec();
        let init_xipos: Vec<[MjtNum; 3]> = data.xipos().to_vec();

        // Step 50 times with the off-center force
        for _ in 0..50 {
            data.step();
        }

        let post_xmat = data.xmat();
        let post_xipos = data.xipos();

        assert_eq!(post_xmat.len(), nbody);
        assert_eq!(post_xipos.len(), nbody);

        // Free body xipos should change (it falls and translates)
        let pos_changed = (0..3).any(|j| (post_xipos[b_free.id][j] - init_xipos[b_free.id][j]).abs() > 1e-6);
        assert!(pos_changed, "free body xipos should change as it moves");

        // Free body xmat should change (off-center force induces rotation)
        let mat_changed = (0..9).any(|j| (post_xmat[b_free.id][j] - init_xmat[b_free.id][j]).abs() > 1e-12);
        assert!(mat_changed, "free body xmat should change with off-center force");

        // FFI cross-validation
        for i in 0..nbody {
            for j in 0..9 {
                assert_eq!(post_xmat[i][j], unsafe { *data.ffi().xmat.add(i * 9 + j) });
            }
            for j in 0..3 {
                assert_eq!(post_xipos[i][j], unsafe { *data.ffi().xipos.add(i * 3 + j) });
            }
        }
    }

    /// Runs simulation and verifies dynamic subtree quantities (subtree_com,
    /// subtree_linvel, subtree_angmom) change and match FFI after stepping.
    #[test]
    fn test_force_cast_multi_step_subtree_dynamics() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nbody = model.ffi().nbody as usize;
        let init_subtree_com: Vec<[MjtNum; 3]> = data.subtree_com().to_vec();

        for _ in 0..60 {
            data.step();
        }

        let post_subtree_com = data.subtree_com();
        let post_subtree_linvel = data.subtree_linvel();
        let post_subtree_angmom = data.subtree_angmom();

        assert_eq!(post_subtree_com.len(), nbody);
        assert_eq!(post_subtree_linvel.len(), nbody);
        assert_eq!(post_subtree_angmom.len(), nbody);

        // World subtree_com should change (bodies are falling)
        let world_com_diff: MjtNum = (0..3)
            .map(|j| (post_subtree_com[0][j] - init_subtree_com[0][j]).abs())
            .sum();
        assert!(world_com_diff > 1e-6,
            "world subtree_com should shift as bodies fall");

        // FFI cross-validation
        for i in 0..nbody {
            for j in 0..3 {
                assert_eq!(post_subtree_com[i][j], unsafe { *data.ffi().subtree_com.add(i * 3 + j) });
                assert_eq!(post_subtree_linvel[i][j], unsafe { *data.ffi().subtree_linvel.add(i * 3 + j) });
                assert_eq!(post_subtree_angmom[i][j], unsafe { *data.ffi().subtree_angmom.add(i * 3 + j) });
            }
        }
    }

    /// Test swap of [`MjModel`] borrowed by [`MjData`].
    #[test]
    fn test_model_swap() {
        const OLD_TIMESTEP: f64 = 0.002;
        const NEW_TIMESTEP: f64 = 0.1;

        let mut model_template = Box::new(MjSpec::new().compile().unwrap());
        model_template.opt_mut().timestep = OLD_TIMESTEP;

        let model = model_template.clone();
        let mut data = MjData::new(model);

        model_template.opt_mut().timestep = NEW_TIMESTEP;
        model_template = data.swap_model(model_template);
        assert_eq!(model_template.opt().timestep, OLD_TIMESTEP);
        assert_eq!(data.model().opt().timestep, NEW_TIMESTEP);
    }

    /// Exercises the `nsensordata` arm of `mj_model_dyn_range!` by calling
    /// `data.sensor("jp")` on a model
    /// that contains a single `jointpos` sensor.
    #[test]
    fn test_sensor_info_nsensordata_arm() {
        const SENSOR_MODEL: &str = r#"<mujoco>
  <worldbody>
    <body>
      <joint name="hinge" type="hinge"/>
      <geom size="0.1"/>
    </body>
  </worldbody>
  <sensor>
    <jointpos name="jp" joint="hinge"/>
  </sensor>
</mujoco>"#;
        let model = MjModel::from_xml_string(SENSOR_MODEL).expect("model load failed");
        let data = model.make_data();
        let info = data.sensor("jp").expect("sensor 'jp' not found");
        let view = info.view(&data);
        // A jointpos sensor outputs exactly 1 scalar value.
        assert_eq!(view.data.len(), 1, "jointpos sensor must produce 1 sensordata element");
    }

    /// Exercises the `get, [... & $type ...]` and `with, get, [...]` arms of `getter_setter!`
    /// via `MjData::energy()`, which returns `&[MjtNum; 2]`.
    #[test]
    fn test_energy_ref_getter_arms() {
        let model = MjModel::from_xml_string(MODEL).expect("model load failed");
        let mut data = model.make_data();
        data.forward();
        data.energy_pos();
        data.energy_vel();

        // The balls stand above the floor and nothing moves yet, so the potential slot is
        // nonzero and the kinetic slot is exactly zero. An accessor that reads a wrong offset,
        // or that swaps the two slots, fails one of the two.
        let energy: &[MjtNum; 2] = data.energy();
        assert_ne!(energy[0], 0.0, "potential energy at rest above the floor");
        assert_eq!(energy[1], 0.0, "kinetic energy at rest");

        // Independent derivation: kinetic energy is 0.5 * qvel' * M * qvel.
        let nv = model.nv() as usize;
        data.qvel_mut()[0] = 0.5;
        data.qvel_mut()[7] = -0.25;
        data.forward();
        data.energy_vel();
        let mut mass = vec![0.0; nv * nv];
        data.full_m(&mut mass).unwrap();
        let qvel = data.qvel();
        let expected = 0.5 * (0..nv)
            .map(|i| qvel[i] * (0..nv).map(|j| mass[i * nv + j] * qvel[j]).sum::<MjtNum>())
            .sum::<MjtNum>();
        // Guards the comparison against passing on two zeroes, which is what a `qvel_mut()`
        // that writes to a wrong offset would produce.
        assert!(expected > 0.0, "the derived kinetic energy must be positive");
        assert!(
            (data.energy()[1] - expected).abs() < 1e-12,
            "kinetic energy {} does not match 0.5 * qvel' M qvel = {expected}", data.energy()[1]
        );
    }

    /// Exercises the `eval_or_expand! @eval true` path via `MjData::energy_mut()`,
    /// which is generated inside `getter_setter!` arm 2 when `allow_mut` is absent
    /// (defaults to true).
    #[test]
    fn test_energy_mut_eval_or_expand_true() {
        let model = MjModel::from_xml_string(MODEL).expect("model load failed");
        let mut data = model.make_data();
        data.energy_pos();
        let energy_mut: &mut [MjtNum; 2] = data.energy_mut();
        energy_mut[0] = 1.23;
        assert!(
            (data.energy()[0] - 1.23).abs() < 1e-12,
            "written energy value must be readable back"
        );
    }

    /// Verifies that the body view `awake` field returns a single-element slice
    /// that matches the corresponding entry in `data.body_awake()`.
    #[test]
    fn test_body_view_awake_field() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let body_info = data.body("b_free").unwrap();
        let view = body_info.view(&data);

        /* Verify field dimensions */
        assert_eq!(view.awake.len(), 1);

        /* Verify alignment with the top-level array slice */
        assert_eq!(view.awake[0], data.body_awake()[body_info.id]);
    }

    /// Verifies that the tendon view `efcadr` field returns a single-element slice
    /// that matches the corresponding entry in `data.tendon_efcadr()`.
    #[test]
    fn test_tendon_view_efcadr_field() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let tendon_info = data.tendon("ten1").unwrap();
        let view = tendon_info.view(&data);

        /* Verify field dimensions */
        assert_eq!(view.efcadr.len(), 1);

        /* Verify alignment with the top-level array slice */
        assert_eq!(view.efcadr[0], data.tendon_efcadr()[tendon_info.id]);
    }

    /// Verifies that `dof_island`, `map_dof2idof`, and `dof_awake_ind` all have
    /// length `nv` and are backed by the correct FFI pointers.
    #[test]
    fn test_dof_island_map_dof2idof_dof_awake_ind_lengths() {
        let model = MjModel::from_xml_string(FORCE_MODEL).unwrap();
        let mut data = model.make_data();
        data.forward();

        let nv = model.ffi().nv as usize;

        assert_eq!(data.dof_island().len(), nv);
        assert_eq!(data.map_dof2idof().len(), nv);
        assert_eq!(data.dof_awake_ind().len(), nv);

        for i in 0..nv {
            assert_eq!(data.dof_island()[i], unsafe { *data.ffi().dof_island.add(i) });
            assert_eq!(data.map_dof2idof()[i], unsafe { *data.ffi().map_dof2idof.add(i) });
            assert_eq!(data.dof_awake_ind()[i], unsafe { *data.ffi().dof_awake_ind.add(i) });
        }
    }

    /// Drives the generated sanitizer probes over every dynamic array of |MjData|. Under `/asan`
    /// MuJoCo defines `mjUSEASAN` and poisons the arena past `parena`, so a length that overruns
    /// its array faults here instead of returning a plausible number.
    ///
    /// The safe probe runs on a fresh |MjData|, before any pipeline stage. That is the claim the
    /// safe accessors make: a caller may read them without running anything first. The unsafe
    /// probe runs only after the solver has filled the arena.
    #[test]
    fn test_probe_dynamic_arrays_stays_in_bounds() {
        // MuJoCo builds `efm_L` for the CG solver, and only without IPC contacts.
        let cg_model = crate::util::testing::DEFORMABLE_MODEL
            .replace("solver='Newton'", "solver='CG'").replace("ipc='true'", "ipc='false'");
        for xml in [MODEL, crate::util::testing::DEFORMABLE_MODEL, &cg_model] {
            let model = MjModel::from_xml_string(xml).unwrap();
            let mut data = model.make_data();
            data.probe_dynamic_arrays();

            // Every stage must have run: the unsafe probe reads the arrays the solver fills.
            for _ in 0..5 {
                data.step();
            }
            assert!(data.ffi().nefc > 0, "the model must build constraints for the probe to mean anything");
            assert_eq!(data.ffi().nefmL > 0, xml == cg_model);
            data.probe_dynamic_arrays();

            // SAFETY: the loop above ran the full pipeline, so every arena array holds computed values.
            unsafe { data.probe_dynamic_arrays_unsafe() };
        }
    }

    #[test]
    fn test_set_keyframe() {
        let mut model = MjModel::from_xml_string(
            "<mujoco><worldbody><body><joint type=\"slide\"/><geom size=\".1\"/></body></worldbody>
             <keyframe><key qpos=\"0\"/><key qpos=\"0\"/></keyframe></mujoco>").unwrap();
        let mut data = MjData::new(&mut model);
        data.qpos_mut()[0] = 0.25;
        data.save_keyframe(1).unwrap();
        assert_eq!(data.model().key_qpos()[1], 0.25);
        assert!(data.save_keyframe(2).is_err());
    }

    #[test]
    fn test_set_const() {
        let mut data = MjData::new(Box::new(MjModel::from_xml_string(MODEL).unwrap()));
        unsafe { data.model_mut() }.body_mass_mut()[1] = 2.0;
        data.set_const();
        assert_relative_eq!(data.model().body_invweight0()[1][0], 0.5, epsilon=1e-9);
    }

    #[test]
    fn test_contact_force() {
        let mut data = MjData::new(Box::new(MjSpec::new().compile().unwrap()));
        data.step();
        assert_eq!(data.ncon(), 0);
        assert!(matches!(data.try_contact_force(0), Err(MjDataError::IndexOutOfBounds { kind: "contact", id: 0, upper: 0 }))) ;
    }

    #[test]
    fn test_is_point_inside_site() {
        let model = MjModel::from_xml_string("<mujoco><worldbody><body pos='1 0 0'>
            <site type='box' size='0.1 0.1 0.1'/></body></worldbody></mujoco>").unwrap();
        let mut data = MjData::new(Box::new(model));
        data.forward();
        assert!(data.is_point_inside_site(0, &[1.05, 0.0, 0.0]));
        assert!(!data.is_point_inside_site(0, &[0.0, 0.0, 0.0]));
        assert!(matches!(
            data.try_is_point_inside_site(1, &[0.0; 3]),
            Err(MjDataError::IndexOutOfBounds { kind: "site_id", id: 1, upper: 1 })
        ));
    }

    #[test]
    #[should_panic(expected = "unknown bit")]
    fn test_state_size_unknown_spec_bit_panics() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        model.state_size(1 << MjtState::mjNSTATE as u32);
    }

    #[test]
    #[should_panic(expected = "unknown bit")]
    fn test_copy_state_unknown_spec_bit_panics() {
        let model = MjModel::from_xml_string(MODEL).unwrap();
        let source = model.make_data();
        let mut destination = model.make_data();
        let _ = destination.copy_state_from_data(&source, 1 << MjtState::mjNSTATE as u32);
    }
}
