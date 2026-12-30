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
- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>model_opt_mut` is now an ``unsafe fn``.
  Use :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>set_model_opt` :sup:`new` instead.
  See :ref:`the migration guide <migrate_8_0_unsafe_options>`.
- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>tree_awake_mut` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>body_awake_mut` are now ``unsafe fn``,
  because MuJoCo does not check the values. The latter also applies to the body view (``awake``).
  These are outputs which are not to be changed in any case.
- The methods ``set_threadlock`` and ``with_threadlock`` of
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData` have been removed, because
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>threadlock` is internal state of MuJoCo.
- The method ``solver_niter_mut`` of :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData` has been removed, because
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>solver_niter` is an output of the solver.
- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>flexedge_rigid_mut` is now an ``unsafe fn``,
  and :docs-rs:`~mujoco_rs::wrappers::mj_model::<struct>MjModelLayout` now also compares this array.
- (runtime-breaking) ``MjModelLayout`` now contains every size that MuJoCo uses to allocate the model,
  thus models whose names or asset paths differ in total length are now incompatible.
- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>mesh_vert_mut` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>mesh_polynormal_mut` are now ``unsafe fn``.
  MuJoCo requires finite vertices and convex mesh faces with matching normals.
- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tendon_stiffness_mut`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tendon_stiffnesspoly_mut`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tendon_damping_mut` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tendon_dampingpoly_mut` are now ``unsafe fn``.
  These fields are also read-only in the mutable tendon view.
  After changing them from or to zero, call
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>set_const`.
  That call overwrites the simulation state, so restore the state or reset the data afterwards.
- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>body_sameframe_mut` is now an ``unsafe fn``.
  This field is also read-only in the mutable body view.
- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tree_sleep_policy_mut` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>flex_edgeequality_mut` are now ``unsafe fn``,
  because MuJoCo checks the values only during model compilation.
- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>swap_model` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>try_swap_model` now also call
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>forward` when the new model:

  - enables sleep;
  - changes the ``jacobian`` option, the friction cone or the stiffness of a flex;
  - changes the integrator from or to discrete.

  If the new model has sleep enabled, this also wakes all trees.
- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>copy_to` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>copy_visual_to` now do the same on the destination.
  Here, the model of the destination counts as the new model.
  ``copy_visual_to`` checks the flex stiffness only when the destination enables sleep and uses the discrete integrator.
  :docs-rs:`~~mujoco_rs::wrappers::mj_batch::<struct>MjBatch::<method>copy_data_into` does the same
  for a persistent batch.
- The following |mj_data| methods now panic when the results (from prior MuJoCo pipeline stages)
  that they need are missing, or when old results that they do not reset are still present
  (``make_constraint``, ``island``). See :ref:`the migration guide <migrate_8_0_stages>`:

  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>step2` (also when the options
    do not support an enabled IPC flex contact);
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>forward_skip`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>inverse_skip`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>fwd_velocity`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>fwd_constraint`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>euler`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>implicit`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>inv_velocity`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>inv_constraint`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>compare_fwd_inv`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>transmission`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>collision`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>make_constraint`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>island`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>project_constraint`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>reference_constraint`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>constraint_update`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>print`;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>print_formatted`.

- A flex can have one material per element. Consequently, on
  :docs-rs:`~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex`,

  - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>material` now returns an iterator
    over the material names instead of a ``&str``;
  - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>set_material` now accepts a list of
    material names, in the form of a space-separated string.
  - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>append_material` :sup:`new`
    appends a new material to the list. This should be used when setting materials with **spaces** in their name.
  - ``with_material`` has been removed.

- :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsGeom::<method>plugin_mut`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsMesh::<method>plugin_mut` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsActuator::<method>plugin_mut`
  (and their getters ``plugin``) are no longer available for members inside a tree of a default class.
  MJCF does not support this in any case, thus this is simultaneously a bug fix. Set the plugin on each element instead.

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
- (runtime-breaking) :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvFigure::<method>draw` no longer
  panics for a negative ``legendoffset``. This is now a safety requirement of the call.
- :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>set_scale` now returns a ``Result``.
  :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>with_scale`
  panics under conditions where ``set_scale`` would return an error.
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

- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>set_state` now writes nothing when it returns
  :docs-rs:`~~mujoco_rs::error::<enum>MjDataError::<variant>InvalidHistoryCursor`.
- A negative ``linepnt`` of a :docs-rs:`~mujoco_rs::wrappers::mj_visualization::<type>MjvFigure` now counts
  as an empty plot instead of causing a panic.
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
- :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjSpec::<method>add_flex_with_class` :sup:`new`
  creates a flex with values inherited from the given default class.
- :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjFlexcompConfig::<structfield>default_class` :sup:`new`
  configures the (name of) default class of a generated flex.
- :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsMesh::<method>set_userfacetexcoord`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsMesh::<method>set_userfacenormal`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>set_elemtexcoord` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsSkin::<method>set_face` are no longer
  ``unsafe``, because MuJoCo checks these attributes during |mj_spec| compilation.

*Data*

- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>efm_diag`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>efm_fluid`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>efm_ts` and their ``_mut`` variants
  are no longer ``unsafe``.
- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>efc_j_rownnz`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>efc_j_rowadr`,
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>efc_j_rowsuper` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>efc_j_colind` are no longer ``unsafe``.
  They now return an empty slice when the constraint Jacobian is dense. Their ``_mut`` variants remain ``unsafe``.

*Model*

- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>flex_centered_mut` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>wrap_prm_mut` are no longer ``unsafe``.

*Prelude*

- The prelude now exports :docs-rs:`~mujoco_rs::wrappers::mj_editing::<struct>MjsBody`, and also
  :docs-rs:`~mujoco_rs::viewer::<struct>MjViewer` and
  :docs-rs:`~mujoco_rs::renderer::<struct>MjRenderer` when their Cargo features are enabled.

*Viewer*

- The physics panel can now select the friction mixing rule and the solver parameter mixing rule.
- The physics panel now accepts ``0`` to ``3`` for "SDF Iter" and no longer shows "SDF Init", which MuJoCo ignores.
- Copying and pasting text in the user interface now uses the system clipboard.

.. rubric:: Bug fixes

- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>actuator_input_name` now returns ``None``
  for all out-of-range indices, including those that don't fit in an ``i32``.
- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>is_asset_compatible_with_model` no longer
  refuses a model with equal assets but different bodies or geoms.
- :docs-rs:`~~mujoco_rs::renderer::<struct>MjRenderer::<method>sync_data` now updates the near and far planes
  for a compatible model too, thus the depth is correct when the new model has a different extent.
- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>from_xml_string` can now load XML
  that refers to a file named ``model.xml``.
- Dropping a |mj_renderer| now releases its OpenGL context, such that a viewer can open on the same thread (on X11).
- :docs-rs:`~~mujoco_rs::renderer::<struct>MjRenderer::<method>save_rgb`,
  :docs-rs:`~~mujoco_rs::renderer::<struct>MjRenderer::<method>save_depth` and
  :docs-rs:`~~mujoco_rs::renderer::<struct>MjRenderer::<method>save_depth_raw` now return an error
  when saving failed at the I/O level.
- A |mj_renderer| that uses ``winit`` as a fallback no longer waits for an event
  from the display server (which never arrived on X11).
- |mj_viewer|:

  - Dropping the viewer on Wayland no longer hangs or crashes when another crate enables the ``clipboard`` feature
    of ``egui-winit``.
  - A click made when the viewer opens, but the scene is not yet updated, no longer stops the process.
  - Updating a mesh in the viewer can no longer corrupt memory when the viewer later recomputes its passive data.
  - Physics and visualization panels can no longer revert model changes made by another sync
    (performed in a separate thread).
  - If states contain NaN, comparison no longer evaluates to false, thus avoiding copying over NaNs
    to the target.
  - Pressing the Escape key in the exit modal no longer triggers MuJoCo's tracking camera to be freed.
  - The camera list no longer discards the view of the free camera.
  - The "Orthographic" checkbox now changes the current camera immediately.
  - MuJoCo's font of overlay text is now scaled with the window's scaling correctly (e.g., on high-DPI displays).
  - Screenshots now save with millisecond timestamps thus preventing overwrites of each other when they were taken
    in the same second.
- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>step2` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>euler` no longer cause an out-of-bounds read
  when called after ``collision`` or ``inverse``.
  This happened with the discrete integrator, sleep enabled and an elastic flex.
- :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>kinematics` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>forward_kinematics` now drop
  the constraint islands when they wake a tree.
  This prevents an out-of-bounds read in later steps, and applies only to the discrete integrator
  with sleep enabled.
- The ``cpp-viewer`` Cargo feature now links with archives that GCC made with link-time optimization.
- :docs-rs:`~mujoco_rs::wrappers::mj_model::<struct>MjModelLayout` no longer contains the mesh polygon tables
  and the text content, making a model with differing text of equal length now compatible.
  It also no longer contains the flex fields that depend on numeric values or the solver, thus a changed
  flex damping no longer makes a model incompatible.
- :docs-rs:`~~mujoco_rs::cpp_viewer::<struct>MjCppViewerSharedState::<method>sync` now also calls
  ``MjData::forward`` when the user changes the ``jacobian`` option or the friction cone in the C++ viewer,
  or changes the integrator from or to discrete.
- A MuJoCo warning that contains invalid UTF-8 (e.g., text that MuJoCo cut inside a character) no longer
  stops the process when
  :docs-rs:`~~mujoco_rs::logging::<fn>install_logging_hook` is used.

.. rubric:: Other changes

- Removed the checks for errors that MuJoCo now handles itself:

  - :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>update` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>update_with_catmask` accept any
    ``vis.quality.numslices``.
    This also affects :docs-rs:`~~mujoco_rs::renderer::<struct>MjRenderer::<method>sync_data`.
  - :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvPerturb::<method>move_` does nothing for an
    out-of-range ``select``, instead of a panic.
  - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjSpec::<method>encode` and
    :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>encode` (and their
    ``encode_with_vfs`` variants) return an error for an empty path, instead of a panic.
  - :docs-rs:`~~mujoco_rs::wrappers::fun::utility::<fn>mju_normalize` returns 0 for an empty slice, instead of a
    panic.
