//! Definition of MjOption.
use crate::mujoco_c::{mjOption, mj_defaultOption};
use crate::util::default_from_c;

/// Simulation options (timestep, integrator, flags, etc.).
pub type MjOption = mjOption;

default_from_c!(MjOption, mj_defaultOption);
