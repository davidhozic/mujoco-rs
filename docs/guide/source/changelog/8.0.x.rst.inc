8.0.0 (MuJoCo 4.2.0)
=====================

.. rubric:: Breaking changes

- MuJoCo-rs now builds against MuJoCo 4.2.0 FFI.
  This directly affects all the wrappers. A separate changelog will not be provided.
  See MuJoCo's changelog for this release:
  https://mujoco.readthedocs.io/en/4.2.0/changelog.html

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

.. rubric:: New features and improvements

*Model editing*

- The string lists of the ``Mjs*`` types that have an ``append_*`` method can now be read, for example with
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>nodebody` :sup:`new` and
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsSkin::<method>bodyname` :sup:`new`.
- :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsBody::<method>try_add_flexcomp` now accepts a
  :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjFlexcompConfig::<structfield>cellcount` with more
  nodes than the flex has points.

*Viewer*

- The physics panel can now select the friction mixing rule and the solver parameter mixing rule.

.. rubric:: Bug fixes

- :docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>is_asset_compatible_with_model` no longer
  refuses a model with equal assets but different bodies or geoms.
- :docs-rs:`~mujoco_rs::wrappers::mj_model::<struct>MjModelLayout` no longer contains the mesh polygon tables,
  the flex shell cage diagonals and the text content, making a model with differing text now compatible.
