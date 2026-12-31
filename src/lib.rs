//! # MuJoCo-rs
//! A wrapper around the MuJoCo C library with a Rust-native viewer.
//! If you're familiar with MuJoCo, this should be pretty straightforward to use as the wrappers
//! mainly encapsulate some C structs or just rename them to match Rust's PascalCase style.
//!
//! The main structs are [`wrappers::mj_model::MjModel`] and [`wrappers::mj_data::MjData`].
//! These two structs (and some others) wrap the C structure in order to achieve memory safety.
//!
//! Their fields aren't publicly exposed and can instead be manipulated through views
//! (e.g., [`MjData::joint`](wrappers::mj_data::MjData::joint) and then
//! [`wrappers::mj_data::MjJointDataInfo::view_mut`]).
//! To access the wrapped attributes directly, call the corresponding `ffi()` methods
//! (e.g., [`MjData::ffi`](wrappers::mj_data::MjData::ffi)).
//!
//! ## MuJoCo version
//!
//! MuJoCo-rs relies on MuJoCo [4.2.0](https://github.com/google-deepmind/mujoco/releases/tag/4.2.0).
//!
//! ## Documentation
//! A more guided documentation can be obtained [here](https://mujoco-rs.readthedocs.io/en/v8.0.x/).
//!
//! ### Missing library errors
//! Guided documentation also contains information on how to **configure MuJoCo**.
//! MuJoCo-rs cannot fully configure it itself due to MuJoCo being a shared C library. As a result, you may encounter
//! **load-time errors** about **missing libraries**.
//!
//! Information on how to configure MuJoCo and resolve these issues is available
//! [here](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html#mujoco).
//!
//! ## 3D viewer
//! The Rust-native viewer is available ([`viewer::MjViewer`]) when the `viewer` / `viewer-ui` feature is enabled.
//! MuJoCo's C++ one ([`crate::cpp_viewer::MjViewerCpp`]) is available when the `cpp-viewer` feature is enabled.
//! The C++ viewer, however, requires static linking to a patched MuJoCo build, either compiled manually
//! or downloaded with the `download-static-mujoco` feature, like described [here](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html#static-linking).
//!
//! ## Model editing
//! [`MjModel`](wrappers::mj_model::MjModel) can be procedurally generated through the model editing module.
//! The specification representing the model is [`wrappers::mj_editing::MjSpec`].
//!
//! ## Functions
//! Most functions are wrapped under methods at different structs. Some functions
//! are available under the [`wrappers::fun`] module.
//!
//! If a certain function can't be found, you can use the raw FFI bindings, available under
//! the [`mujoco_c`] module. Note that to access the lower-level ffi structs inside wrappers,
//! `ffi()` or `ffi_mut()` must be called (e.g., [`MjData::ffi`](wrappers::mj_data::MjData::ffi) and [`MjModel::ffi`](wrappers::mj_model::MjModel::ffi)).
//!
//! ## Logging
//! MuJoCo-rs sends its own events to the [`log`] crate, with the
//! emitting module path as the target. [`logging::install_logging_hook`] routes MuJoCo's own
//! messages to the same crate, and [`logging::set_log_handler`] routes them to a handler of the
//! program instead.
//!
//! # Cargo features
//! This crate has the following public features:
//! - `viewer`: enables the Rust-native MuJoCo viewer.
//!
//!   - `viewer-ui`: enables the (additional) user UI within the viewer.
//!     This also allows users to add custom [`egui`](https://docs.rs/egui/0.36.1/egui/) widgets to the viewer.
//!
//! - `cpp-viewer`: enables the Rust wrapper around the C++ MuJoCo viewer.
//!   This requires static linking to a modified fork of MuJoCo, as described in [installation](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html#static-linking).
//! - `renderer`: enables offscreen rendering for writing RGB and
//!   depth data to memory or file.
//!
//!   - `renderer-winit-fallback`: enables the invisible window fallback (based on winit) when offscreen
//!     rendering fails to initialize. Note that true offscreen rendering is only available on Linux platforms
//!     when the video driver supports it. On Windows and macOS, this feature must always be
//!     enabled when the `renderer` feature is enabled.
//!
//! - `download-dynamic-mujoco`: MuJoCo dependency will be automatically downloaded, as a dynamic library,
//!   from the official MuJoCo repository.
//!
//!   - This is only available on Linux and Windows.
//!   - The environment variable `MUJOCO_DOWNLOAD_DIR` must be set to the absolute path of the download location.
//!   - Downloaded MuJoCo library is still a shared library. See
//!     [installation](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html#mujoco)
//!     for information on complete configuration.
//!
//! - `download-static-mujoco`: MuJoCo dependency will be automatically downloaded,
//!   as a static library, from an **unofficial** MuJoCo fork.
//!
//!   - This is only available on Linux, Windows and macOS.
//!   - The environment variable `MUJOCO_DOWNLOAD_DIR` can be set to the absolute path of the download
//!     location (if not given, it will be downloaded somewhere within the `target/` directory).
//!
//! - `pkg-config`: MuJoCo dependency will be located through pkg-config.
//!
//!   - This is only available on Linux and macOS.
//!   - This can not be combined with the automatic download features.
//!
//! By default, no optional features are enabled. Enable the features you need explicitly
//! (e.g. `cargo add mujoco-rs --features "viewer-ui renderer-winit-fallback"` for support
//! with the viewer and the viewer's extra UI, and the render with invisible window as a fallback).
//!
//! On macOS, the visualization features (`viewer` and `renderer`) do not work without
//! patching the `glutin` dependency. See
//! [installation](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html#macos-glutin-patch)
//! for instructions.
//!
//!
use std::ffi::CStr;

pub mod wrappers;
pub mod logging;
pub mod prelude;
pub mod util;
pub mod error;


#[cfg(feature = "renderer")]
pub mod renderer;

#[cfg(feature = "viewer")]
pub mod viewer;

#[cfg(feature = "cpp-viewer")]
pub mod cpp_viewer;

#[allow(warnings, clippy::approx_constant)]
/// Raw MuJoCo C API FFI bindings (auto-generated).
pub mod mujoco_c;

#[cfg(any(feature = "viewer", feature = "renderer-winit-fallback"))]
mod winit_gl_base;

#[cfg(any(feature = "viewer", feature = "renderer"))]
pub mod vis_common;

#[cfg(miri)]
pub mod miri;


/// Returns the version string of the MuJoCo library.
///
/// # Panics
/// Panics if the MuJoCo version string is not valid UTF-8.
pub fn mujoco_version() -> &'static str {
    let arr = unsafe { mujoco_c::mj_versionString() };
    unsafe { CStr::from_ptr(arr).to_str().unwrap() }
}

#[cfg(test)]
mod tests {
    #[allow(unused)]
    pub(crate) fn test_leaks() {
        use std::hint::black_box;

        use wrappers::mj_model::MjModel;
        use super::*;

        const N_ITEMS: usize = 10000;
        const N_REPEATS: usize = 1000;
        const EXAMPLE_MODEL: &str = "
        <mujoco>
        <worldbody>
            <light ambient=\"0.2 0.2 0.2\"/>
            <body name=\"ball\">
                <geom name=\"sphere\" pos=\".2 .2 .2\" size=\".1\" rgba=\"0 1 0 1\"/>
                <joint name=\"sphere\" type=\"free\"/>
            </body>

            <geom name=\"floor\" type=\"plane\" size=\"10 10 1\" euler=\"5 0 0\"/>

        </worldbody>
        </mujoco>
        ";

        for _ in 0..N_REPEATS {
            let model = MjModel::from_xml_string(EXAMPLE_MODEL).expect("failed to load the model.");
            for mut data in (0..N_ITEMS).map(|_| model.make_data()) {
                data.joint("sphere").unwrap().view_mut(&mut data).qpos[0] /= 2.0;
                data.step();
                black_box(&data);
            }
        }
    }
}
