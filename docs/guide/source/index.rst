=======================
MuJoCo-rs
=======================


.. image:: https://img.shields.io/docsrs/mujoco-rs/8.0.0
    :target: https://docs.rs/mujoco-rs/8.0.0/mujoco_rs/


.. image:: https://img.shields.io/crates/v/mujoco-rs.svg
    :target: https://crates.io/crates/mujoco-rs

.. image:: https://img.shields.io/badge/license-MIT%20or%20Apache--2.0%20with%20reservation-blue?logo=github
   :target: https://github.com/davidhozic/mujoco-rs/blob/v8.0.x/LICENSE
   :alt: License: MIT OR Apache-2.0, with a reservation of rights


MuJoCo bindings and wrappers for the Rust programming language.
Includes a Rust-native :ref:`mj_rust_viewer` and also bindings to a modified C++ one.

`MuJoCo <https://mujoco.org/>`_ is a general purpose physics simulator.

MuJoCo version
=======================
MuJoCo-rs uses FFI bindings to MuJoCo |MUJOCO_VERSION_BOLD|.


Main features
=======================
MuJoCo-rs tries to stay close to MuJoCo's C API, with a few additional features for ease of use.
The main features on top of MuJoCo include:

- Safe wrappers around structs:

  - Automatic allocation and cleanup.
  - Lifetime checks.

- Methods as function wrappers.
- Easy manipulation of simulation data via :ref:`attribute_views` (named access).
- High-level :ref:`model_editing`.
- :ref:`visualization`:

  - :ref:`mj_renderer`: offscreen rendering to array or file (enabled by the ``renderer`` feature).
  - :ref:`mj_rust_viewer`: onscreen visualization (enabled by the ``viewer`` feature, or ``viewer-ui`` for an added UI).

    .. image:: ../../img_common/viewer_spot.gif
        :width: 50%


Installation
=======================
For installation, see :ref:`installation`.


.. _opt-cargo-features:

Optional Cargo features
=======================
Optional Cargo features can be enabled:

- ``viewer``: enables the Rust-native MuJoCo viewer.

  - ``viewer-ui``: enables the (additional) user UI within the viewer.
    This also allows users to add custom `egui <https://docs.rs/egui/0.36.1/egui/>`_ widgets to the viewer.

- ``cpp-viewer``: enables the Rust wrapper around the C++ MuJoCo viewer.
  This requires static linking to a modified fork of MuJoCo, as described in :ref:`installation`.
- ``renderer``: enables offscreen rendering for writing RGB and
  depth data to memory or file.

  - ``renderer-winit-fallback``: enables the invisible window fallback (based on winit) when offscreen
    rendering fails to initialize. Note that true offscreen rendering is only available on Linux platforms
    when the video driver supports it. On Windows and macOS, this feature must always be
    enabled when the ``renderer`` feature is enabled.

- ``download-dynamic-mujoco``: MuJoCo dependency will be automatically downloaded, as a dynamic library,
  from the official MuJoCo repository.

  - This is only available on Linux and Windows.
  - The environment variable ``MUJOCO_DOWNLOAD_DIR`` must be set to the absolute path of the download location.
  - Downloaded MuJoCo library is still a shared library; see :ref:`mujoco_dep`
    for complete configuration details.

- ``download-static-mujoco``: MuJoCo dependency will be automatically downloaded,
  as a static library, from an **unofficial** MuJoCo fork.

  - This is only available on Linux, Windows and macOS.
  - The environment variable ``MUJOCO_DOWNLOAD_DIR`` can be set to the absolute path of the download
    location (if not given, it will be downloaded somewhere within the ``target/`` directory).

- ``pkg-config``: MuJoCo dependency will be located through pkg-config.

  - This is only available on Linux and macOS.
  - This can not be combined with the automatic download features.
  - See :ref:`pkg_config` for complete configuration details.

By default, no optional features are enabled. Enable the features you need explicitly
(e.g. ``cargo add mujoco-rs --features "viewer-ui renderer-winit-fallback"``).

.. note::

    On macOS, the visualization features (``viewer`` and ``renderer``) do not work without
    patching the ``glutin`` dependency. See :ref:`the installation guide <macos-glutin-patch>`
    for instructions.


Table of contents
===================

.. toctree::
   :maxdepth: 2

   installation
   programming/programming
   api
   webassembly
   changelog
   migration
