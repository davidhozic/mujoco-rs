8.0.0 (MuJoCo 4.2.0)
=====================

.. rubric:: Breaking changes

- MuJoCo-rs now builds against MuJoCo 4.2.0 FFI.
  This directly affects all the wrappers. A separate changelog will not be provided.
  See MuJoCo's changelog for this release:
  https://mujoco.readthedocs.io/en/4.2.0/changelog.html

- Some imports of names that are now deprecated in :docs-rs:`mujoco_rs::prelude` and
  :docs-rs:`mujoco_rs::wrappers` no longer compile. This is for example a glob import of both modules.
  See :ref:`the migration guide <migrate_8_0_prelude>`.
- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>constraint_update` no longer has the
  ``flg_cone_hessian`` parameter.
- A flex can have one material per element. Consequently, on
  :docs-rs:`~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex`,

  - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>material` now returns an iterator
    over the material names instead of a ``&str``;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>set_material` now accepts a list of
    material names, in the form of a space-separated string.
  - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>append_material` :sup:`new`
    appends a new material to the list. This should be used when setting materials with **spaces** in their name.
  - ``with_material`` has been removed.

- The fields
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjFlexcompConfig::<structfield>radius`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjFlexcompConfig::<structfield>flatskin` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjFlexcompConfig::<structfield>elastic2d`
  are now optional, because MuJoCo now separates an unset value from an explicit one.
  Passing ``None`` results in an inherited default value.
- Removed deprecated methods (see :ref:`migrate_8_0_0` for the replacements):

  - ``try_add_*`` of :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjSpec` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsBody`, except
    :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjSpec::<method>try_add_default` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsBody::<method>try_add_flexcomp`;
  - ``add_*``, ``add_*_with_class``, ``try_add_*``, ``childclass``, ``set_childclass`` and ``with_childclass`` of
    :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFrame`;
  - ``try_wrap_site``, ``try_wrap_geom``, ``try_wrap_joint`` and ``try_wrap_pulley`` of
    :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsTendon`;
  - ``try_new`` and ``delete_element`` of ``MjSpec``;
  - ``try_clone`` of :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData`.

- Removed unreachable error variants that MuJoCo-rs no longer ever returned:

  - ``LoadFailed`` and ``Unknown`` of :docs-rs:`~~mujoco_rs::error::<enum>MjVfsError`;
  - ``AllocationFailed`` of :docs-rs:`~~mujoco_rs::error::<enum>MjModelError` and
    :docs-rs:`~~mujoco_rs::error::<enum>MjEditError`.
    :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjSpec::<method>try_clone` now returns
    :docs-rs:`~~mujoco_rs::error::<enum>MjEditError::<variant>OperationFailed`;
  - ``SurfaceAttributes`` of :docs-rs:`~~mujoco_rs::error::<enum>GlInitError`.

- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>try_extract_state` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>try_extract_state_into` now return
  :docs-rs:`~~mujoco_rs::error::<enum>MjModelError::<variant>LengthMismatch` for a source of the wrong length.
  The variant ``StateSliceLengthMismatch`` has been removed.

- :docs-rs:`~~mujoco_rs::wrappers::mj_rendering::<struct>MjrContext::<method>overlay` now returns a ``Result``.
  For a text that is not ASCII or that contains DEL, it returns
  :docs-rs:`~~mujoco_rs::error::<enum>MjrContextError::<variant>NonAsciiText` :sup:`new` instead of a panic.
- :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>set_scale` now returns a ``Result``.
  See :ref:`the migration guide <migrate_8_0_scene_scale>`.

.. rubric:: Deprecations

- The :docs-rs:`mujoco_rs::prelude` module now exports only commonly used items, with the goal of
  keeping the common namespace small. Other items can still be imported through the same paths, however,
  they are now deprecated and will cause deprecation warnings.
- All items re-exported directly to the :docs-rs:`mujoco_rs::wrappers` module are also deprecated, as
  different modules have no semantic similarities.

- The following are also deprecated, however due to Rust's limits, we cannot force a compiler deprecation warning:

  .. list-table::
     :header-rows: 1

     * - Item
       - Deprecated in
       - Import from
     * - ``AttachTo``
       - ``mujoco_rs::prelude``
       - :docs-rs:`mujoco_rs::wrappers::mj_editing::<trait>AttachTo`
     * - ``traits``
       - ``mujoco_rs::prelude``, ``mujoco_rs::wrappers``
       - :docs-rs:`mujoco_rs::wrappers::mj_model::traits`
     * - ``SpecElement``
       - ``mujoco_rs::wrappers``
       - :docs-rs:`mujoco_rs::wrappers::mj_editing::<trait>SpecElement` (also in the prelude)
     * - ``SpecItem``
       - ``mujoco_rs::wrappers``
       - :docs-rs:`mujoco_rs::wrappers::mj_editing::<trait>SpecItem` (also in the prelude)

.. rubric:: Error handling

- The following methods now return an error instead of letting MuJoCo stop the process (i.e., explicit checks were added):

  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>init_ctrl_history` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>init_sensor_history` return
    :docs-rs:`~~mujoco_rs::error::<enum>MjDataError::<variant>NonIncreasingTimes`:sup:`new` for ``times``
    that are not strictly increasing.
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>try_ray_hfield` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>try_ray_mesh` return
    :docs-rs:`~~mujoco_rs::error::<enum>MjDataError::<variant>GeomTypeMismatch` :sup:`new` for
    geoms that are not heightfields or meshes, respectively.
    :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>ray_hfield` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>ray_mesh` panic on such mismatches.
  - :docs-rs:`~~mujoco_rs::wrappers::mj_rendering::<struct>MjrContext::<method>set_aux` returns
    :docs-rs:`~~mujoco_rs::error::<enum>MjrContextError::<variant>NoAuxBuffer` :sup:`new` when the buffer
    with given index does not exist.
  - ``MjvScene::set_scale`` returns
    :docs-rs:`~~mujoco_rs::error::<enum>MjSceneError::<variant>ScaleTooSmall` :sup:`new` for a scale
    below ``1e-15``.
  - :docs-rs:`~~mujoco_rs::wrappers::mj_batch::<struct>MjBatch::<method>copy_model_into` returns
    :docs-rs:`~~mujoco_rs::error::<enum>MjBatchError::<variant>IncompatibleModel` also for a model with
    different convex hull sizes.

- The following functions now panic on invalid input instead of letting MuJoCo stop the process (i.e., explicit checks were added):

  - :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>update`,
    :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>update_with_catmask`,
    :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>render` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>find_selection`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvPerturb::<method>start` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvPerturb::<method>move_`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvCamera::<method>move_`,
    :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvCamera::<method>frame` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvCamera::<method>frustum`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvGLCamera::<method>average_camera` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvGeom::<method>connect`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_batch::<struct>MjBatch::<method>step`,
    :docs-rs:`~~mujoco_rs::wrappers::mj_batch::<struct>MjBatch::<method>forward`,
    :docs-rs:`~~mujoco_rs::wrappers::mj_batch::<struct>MjBatch::<method>reset`,
    :docs-rs:`~~mujoco_rs::wrappers::mj_batch::<struct>MjBatch::<method>set_const` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_batch::<struct>MjBatch::<method>rollout`;
  - :docs-rs:`~~mujoco_rs::wrappers::fun::utility::<fn>mju_ray_geom`.


.. rubric:: New features and improvements

*Model editing*

- The string lists of the ``Mjs*`` types that have an ``append_*`` method can now be read, for example with
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>nodebody` :sup:`new` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsSkin::<method>bodyname` :sup:`new`.
- :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsBody::<method>try_add_flexcomp` now accepts a
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjFlexcompConfig::<structfield>cellcount` with more
  nodes than the flex has points.

*Prelude*

- The prelude now exports :docs-rs:`~mujoco_rs::wrappers::mj_editing::<struct>MjsBody`, and also
  :docs-rs:`~mujoco_rs::viewer::<struct>MjViewer` and
  :docs-rs:`~mujoco_rs::renderer::<struct>MjRenderer` when their Cargo features are enabled.

*Viewer*

- The physics panel can now select the friction mixing rule and the solver parameter mixing rule.
- The physics panel now accepts ``0`` to ``3`` for "SDF Iter" and no longer shows "SDF Init", which MuJoCo ignores.

.. rubric:: Bug fixes

- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>is_asset_compatible_with_model` no longer
  refuses a model with equal assets but different bodies or geoms.
- :docs-rs:`~mujoco_rs::wrappers::mj_model::<struct>MjModelLayout` no longer contains the mesh polygon tables,
  the flex shell cage diagonals and the text content, making a model with differing text now compatible.

.. rubric:: Other changes

- Removed the checks for errors that MuJoCo now handles itself:

  - :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>update` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>update_with_catmask` accept any
    ``vis.quality.numslices``.
    This also affects :docs-rs:`~~mujoco_rs::renderer::<struct>MjRenderer::<method>sync_data`.
  - :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvPerturb::<method>move_` does nothing for an
    out-of-range ``select``, instead of a panic.
  - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjSpec::<method>encode` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>encode` return an error for an empty
    path, instead of a panic.
  - :docs-rs:`~~mujoco_rs::wrappers::fun::utility::<fn>mju_normalize` returns 0 for an empty slice, instead of a
    panic.
