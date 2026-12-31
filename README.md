# MuJoCo-rs
[![Guide](https://img.shields.io/badge/Guide-book-white)](https://mujoco-rs.readthedocs.io/en/v8.0.x/)
[![docs.rs](https://img.shields.io/docsrs/mujoco-rs/8.0.0)](https://docs.rs/mujoco-rs/8.0.0/mujoco_rs/)
[![CI](https://img.shields.io/github/actions/workflow/status/davidhozic/mujoco-rs/tests.yml?label=CI)](https://github.com/davidhozic/mujoco-rs/actions)
[![Crates.io](https://img.shields.io/crates/v/mujoco-rs.svg)](https://crates.io/crates/mujoco-rs)

> [!IMPORTANT]
> **Upgrading from 7.x to 8.x?** The 8.0.0 release updated MuJoCo to 4.2.0.
> Read the [migration guide](https://mujoco-rs.readthedocs.io/en/v8.0.x/migration.html)
> before upgrading.

MuJoCo bindings and high-level wrappers for the Rust programming language. Includes a Rust-native viewer and also
bindings to a modified C++ one.

[MuJoCo](https://mujoco.org/) is a general purpose physics simulator.

<p align="center">
<img src="docs/img_common/viewer_spot.gif" alt="The built-in Rust viewer with the Spot robot">
</p>

<p align="center">
Demo of the built-in Rust viewer. Showing a scene from
<a href="https://github.com/google-deepmind/mujoco_menagerie/tree/main/boston_dynamics_spot">MuJoCo's menagerie</a>.
Requires the <code>viewer</code> feature or the <code>viewer-ui</code> feature for UI support.
</p>


## Documentation
More detailed documentation is available at the:
- [**API docs**](https://docs.rs/mujoco-rs/8.0.0/mujoco_rs/)
- [**Guide book**](https://mujoco-rs.readthedocs.io/en/v8.0.x/)

## MuJoCo version
This library uses FFI bindings to MuJoCo **4.2.0**.

## Minimum Rust version
Rust version 1.95 or newer is required.

## Installation
For installation, see the [**guide book**](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html).

### Missing library errors
The guide book also contains information on how to **configure MuJoCo**.
MuJoCo-rs cannot fully configure it itself due to MuJoCo being a shared C library. As a result you may encounter
**load-time errors** about **missing libraries**.

Information on how to configure MuJoCo and resolve these issues is available
[here](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html#mujoco).

## Main features
MuJoCo-rs tries to stay close to MuJoCo's C API, with a few additional features for ease of use.
The main features on top of MuJoCo include:

- Safe wrappers around structs:

  - Automatic allocation and cleanup.
  - Lifetime guarantees.

- Methods as function wrappers.
- Easy manipulation of simulation data via attribute views.
- High-level model editing.
- Integration of MuJoCo's logging with [`log`](https://docs.rs/log/0.4.34/log/).
- Visualization:

  - Renderer: offscreen rendering to array or file.
  - Viewer: onscreen visualization of the 3D simulation.

## Optional Cargo features
Optional Cargo features can be enabled:

- ``viewer``: enables the Rust-native MuJoCo viewer.

  - ``viewer-ui``: enables the (additional) user UI within the viewer.
    This also allows users to add custom [`egui`](https://docs.rs/egui/0.36.1/egui/) widgets to the viewer.

- ``cpp-viewer``: enables the Rust wrapper around the C++ MuJoCo viewer.
  This requires static linking to a modified fork of MuJoCo, as described in [installation](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html#static-linking).
- ``renderer``: enables offscreen rendering for writing RGB and
  depth data to memory or file.

  - ``renderer-winit-fallback``: enables the invisible window fallback (based on winit) when offscreen
    rendering fails to initialize. Note that true offscreen rendering is only available on Linux platforms
    when the video driver supports it. On Windows and macOS, this feature must always be
    enabled when the ``renderer`` feature is enabled.

- ``download-dynamic-mujoco``: MuJoCo dependency will be automatically downloaded, as a dynamic library,
  from the official MuJoCo repository.

  - This is only available on Linux and Windows.
  - The environment variable ``MUJOCO_DOWNLOAD_DIR`` must be
    set to the absolute path of the download location.
  - Downloaded MuJoCo library is still a shared library. See
    [installation](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html#mujoco)
    for information on complete configuration.
  - **Cross-OS downloads are not supported** (e.g. a Windows target from a Linux host).

- ``download-static-mujoco``: MuJoCo dependency will be automatically downloaded,
  as a static library, from an **unofficial** MuJoCo fork.

  - This is only available on Linux, Windows and macOS.
  - The environment variable ``MUJOCO_DOWNLOAD_DIR`` can be
    set to the absolute path of the download location (if not given, it will be downloaded somewhere within the ``target/`` directory).

- ``pkg-config``: MuJoCo dependency will be located through pkg-config.

  - This is only available on Linux and macOS.
  - This can not be combined with the automatic download features.

By default, no optional features are enabled. Enable the features you need explicitly
(e.g. ``cargo add mujoco-rs --features "viewer-ui renderer-winit-fallback"``).

On macOS, the visualization features (``viewer`` and ``renderer``) do not work without
patching the ``glutin`` dependency. See
[installation](https://mujoco-rs.readthedocs.io/en/v8.0.x/installation.html#macos-glutin-patch)
for instructions.


## Example
This example requires the ``viewer`` or the ``viewer-ui`` feature
(``cargo add mujoco-rs --features viewer``).
It launches the viewer and prints the coordinates
of a moving ball to the terminal.
Other examples are available in the
[``examples/``](https://github.com/davidhozic/mujoco-rs/tree/v8.0.x/examples) directory.

```rust
//! Example of using views.
//! The example shows how to obtain a [`MjJointDataInfo`] struct that can be used
//! to create a (temporary) [`MjJointDataView`] to corresponding fields in [`MjData`].
use std::time::Duration;

use mujoco_rs::viewer::MjViewer;
use mujoco_rs::prelude::*;


const EXAMPLE_MODEL: &str = "
<mujoco>
  <worldbody>
    <light ambient=\"0.2 0.2 0.2\"/>
    <body name=\"ball\">
        <geom name=\"green_sphere\" size=\".1\" rgba=\"0 1 0 1\" solref=\"0.004 1.0\"/>
        <joint name=\"ball_joint\" type=\"free\"/>
    </body>

    <geom name=\"floor1\" type=\"plane\" size=\"10 10 1\" euler=\"15 4 0\" solref=\"0.004 1.0\"/>
    <geom name=\"floor2\" type=\"plane\" pos=\"15 -20 0\" size=\"10 10 1\" euler=\"-15 -4 0\" solref=\"0.004 1.0\"/>

  </worldbody>
</mujoco>
";

fn main() {
    /* Load the model and create data */
    let model = MjModel::from_xml_string(EXAMPLE_MODEL).expect("could not load the model");
    let mut data = model.make_data();  // or MjData::new(&model);

    /* Launch a passive Rust-native viewer */
    let mut viewer = MjViewer::builder()
        .max_user_geoms(0)
        .vsync(false)
        .warn_non_realtime(false)
        .build_passive(&model)
        .expect("could not launch the viewer");

    /* Create the joint info */
    let ball_info = data.joint("ball_joint").unwrap();

    /* Obtain the timestep through the wrapped mjModel */
    let timestep = model.opt().timestep;

    while viewer.running() {
        /* Step the simulation and sync the viewer */
        data.step();
        viewer.sync_data(&mut data);  // see rust_viewer_threaded.rs for the multi-threaded variant using ViewerSharedState
        viewer.render().unwrap();

        /* Obtain the view and access first three variables of `qpos` (x, y, z) */
        let xyz = &ball_info.view(&data).qpos[..3];
        println!("The ball's position is: {xyz:.2?}");

        std::thread::sleep(Duration::from_secs_f64(timestep));
    }
}
```
