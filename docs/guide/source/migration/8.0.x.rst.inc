.. _migrate_8_0_0:

Migrating to 8.0.0
==================


Constraint update has no cone Hessian flag
------------------------------------------

:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>constraint_update` no longer has the
``flg_cone_hessian`` parameter. Remove the argument.

.. code-block:: rust

    // Before
    data.constraint_update(&jar, Some(&mut cost), false).unwrap();

    // After
    data.constraint_update(&jar, Some(&mut cost)).unwrap();


Read-only ``threadlock`` and ``solver_niter``
---------------------------------------------
``MjData::set_threadlock`` and ``MjData::with_threadlock`` have been removed, because
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>threadlock` is internal state of MuJoCo.

``MjData::solver_niter_mut`` has been removed, because
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>solver_niter` is an output of the solver.

.. _migrate_8_0_stages:

Pipeline stages need their prior stages
---------------------------------------

Some |mj_data| methods that run or read a single pipeline stage now panic when the results of the prior stages
are missing. Call :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>forward` or
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>step1` first.
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>make_constraint` also panics when old
constraints are still present. Call :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>collision`
directly before it.

.. code-block:: rust

    // Before
    data.step();
    data.make_constraint();

    // After
    data.step();
    data.collision();
    data.make_constraint();


.. _migrate_8_0_unsafe_options:

Changes of physics options on existing data
-----------------------------------------------

:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>model_opt_mut` is now an ``unsafe fn``.
Use :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>set_model_opt` instead.
If you use ``model_opt_mut``, and change the ``jacobian``, the ``cone`` or the ``integrator``,
you must also call :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>step`,
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>step1` or
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>forward` before calling other methods,
in order to recompute the necessary derived quantities
(e.g., contacts, constraints, accelerations and sensor data).

:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>swap_model` and ``set_model_opt``
already recompute these quantities when the ``jacobian`` option or the friction cone changes,
or when the integrator changes from or to discrete.
They also recompute them when sleep becomes enabled.
If sleep is enabled, this also wakes all trees.

.. code-block:: rust

    // Before
    data.model_opt_mut().timestep = 0.001;

    // After
    let mut opt = data.model_opt().clone();
    opt.timestep = 0.001;
    data.set_model_opt(opt);

    // Or, without the copy
    // SAFETY: only the timestep changes.
    unsafe { data.model_opt_mut() }.timestep = 0.001;


Sleep, flex edge, mesh, tendon and frame arrays are unsafe to mutate
--------------------------------------------------------------------

:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tree_sleep_policy_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>flex_edgeequality_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>flexedge_rigid_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>mesh_vert_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>mesh_polynormal_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>body_sameframe_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tendon_stiffness_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tendon_stiffnesspoly_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tendon_damping_mut` and
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>tendon_dampingpoly_mut` are now ``unsafe fn``.
The tendon fields and ``sameframe`` are also read-only in the mutable views.
To change them through a view, use the unsafe ``as_mut_slice`` method of the field.

.. code-block:: rust

    // Before
    model.tree_sleep_policy_mut()[0] = MjtSleepPolicy::mjSLEEP_NEVER;

    // After
    // SAFETY: every tree can use this policy.
    unsafe { model.tree_sleep_policy_mut()[0] = MjtSleepPolicy::mjSLEEP_NEVER; }

:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>tree_awake_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>body_awake_mut` and ``awake`` of the mutable body view
are now also unsafe to mutate. These are outputs which are not to be changed, thus remove such writes.


Models with different lengths of names are incompatible
-------------------------------------------------------

Two models are now compatible only when their names have an equal total length. The same applies to their asset paths.
This affects every method that needs a compatible model, for example
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>swap_model` and
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>copy_to`.
If you rename an element or change the path of an asset, create a new |mj_data| from the new model.

.. code-block:: rust

    // Before
    data.swap_model(renamed_model);

    // After
    let mut data = MjData::new(renamed_model);


A flex has a list of materials
------------------------------

- :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>material` now returns an iterator over the
  material names.
- Removed ``with_material``.
- :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>set_material` replaces the material list
  with the names in a whitespace-separated string.
- :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsFlex::<method>append_material` appends a material name
  into the list of materials. A flex can take no material, one material or one material per element.

.. code-block:: rust

    // Before
    flex.with_material("cloth");
    let name: &str = flex.material();

    // After
    flex.set_material("cloth");  // flex.append_material("cloth")
    let name: Option<&str> = flex.material().next();


Inherited fields of a flexcomp are optional
-------------------------------------------

The fields
:docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjFlexcompConfig::<structfield>radius`,
:docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjFlexcompConfig::<structfield>flatskin` and
:docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjFlexcompConfig::<structfield>elastic2d`
are now an ``Option``. Using ``None`` will result in default values.

.. code-block:: rust

    // Before
    let config = MjFlexcompConfig { radius: 0.01, flatskin: true, elastic2d: 3, ..Default::default() };

    // After
    let config = MjFlexcompConfig {
        radius: Some(0.01), flatskin: Some(true), elastic2d: Some(3), ..Default::default()
    };


Plugins of default classes
--------------------------

:docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsGeom::<method>plugin_mut`,
:docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsMesh::<method>plugin_mut` and
:docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsActuator::<method>plugin_mut`
(and their getters ``plugin``) are no longer available for members of a default class.
Set the plugin on each element instead.

.. code-block:: rust

    // Before
    let geom = spec.add_default("class", None).geom_mut();
    let plugin = geom.plugin_mut();
    plugin.set_active(true);
    plugin.set_name("instance");

    // After
    let geom = spec.world_body_mut().add_geom();
    let plugin = geom.plugin_mut();
    plugin.set_active(true);
    plugin.set_name("instance");


Removed deprecated methods and error variants
---------------------------------------------

.. list-table::
   :header-rows: 1

   * - Before
     - After
   * - ``MjSpec::try_new()``
     - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjSpec::<method>new`
   * - ``MjSpec::delete_element(element)``
     - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<trait>SpecObject::<method>delete` on the element
   * - ``try_add_*`` of ``MjSpec`` and ``MjsBody``, except ``try_add_default`` and ``try_add_flexcomp``
     - ``add_*``, for example :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsBody::<method>add_geom`
   * - ``MjsFrame::add_*``, ``MjsFrame::try_add_*``
     - ``add_*`` of the parent body, then
       :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<trait>FrameChild::<method>with_frame`
   * - ``MjsFrame::add_*_with_class``
     - ``add_*_with_class`` of the parent body, then ``with_frame``
   * - ``MjsFrame::childclass``
     - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<trait>SpecItem::<method>default`
   * - ``MjsFrame::set_childclass``, ``with_childclass``
     - :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<trait>SpecItem::<method>set_default`
   * - ``MjsTendon::try_wrap_*``
     - ``wrap_*``, for example :docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjsTendon::<method>wrap_site`
   * - ``MjModel::try_clone``, ``MjData::try_clone``
     - ``clone``
   * - ``MjModelError::StateSliceLengthMismatch``
     - :docs-rs:`~~mujoco_rs::error::<enum>MjModelError::<variant>LengthMismatch`
   * - ``GlInitError::SurfaceAttributes``
     - :docs-rs:`~~mujoco_rs::error::<enum>GlInitError::<variant>WindowHandle`
   * - ``MjEditError::AllocationFailed``
     - :docs-rs:`~~mujoco_rs::error::<enum>MjEditError::<variant>OperationFailed`
   * - ``MjVfsError::LoadFailed``, ``MjVfsError::Unknown``, ``MjModelError::AllocationFailed``
     - Remove the match arm.

.. code-block:: rust

    // Before
    body.add_frame().with_name("frame").add_geom().with_size([0.1; 3]);

    // After
    body.add_frame().with_name("frame");
    body.add_geom().with_size([0.1; 3]).with_frame("frame").unwrap();

Overlay text errors
-------------------

:docs-rs:`~~mujoco_rs::wrappers::mj_rendering::<struct>MjrContext::<method>overlay` now returns a ``Result``
instead of panicking when any of the input texts are non-ASCII or contain DEL.

.. code-block:: rust

    // Before
    context.overlay(font, gridpos, viewport, "text", None);

    // After
    context.overlay(font, gridpos, viewport, "text", None)?;


.. _migrate_8_0_scene_scale:

Scene scale errors
------------------

:docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>set_scale` now returns a ``Result``.
It returns an error for a scale below ``1e-15``.
:docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>with_scale` panics for such a scale.

.. code-block:: rust

    // Before
    scene.set_scale(2.0);

    // After
    scene.set_scale(2.0)?;


.. _migrate_8_0_prelude:

Smaller prelude and ``wrappers`` exports
----------------------------------------
:docs-rs:`mujoco_rs::prelude` now only includes the more commonly used items, while the rest are deprecated
and will not be available for from-prelude imports in a future version of MuJoCo-rs.
You should import these directly from their respective modules.

Additionally, all re-exports inside :docs-rs:`mujoco_rs::wrappers` are now also deprecated.
In future MuJoCo-rs versions, nothing will be directly re-exported inside :docs-rs:`mujoco_rs::wrappers`, thus
you should update your code to import either from the prelude or directly from respective wrapper modules.

.. code-block:: rust

    // Before
    use mujoco_rs::wrappers::{MjModel, MjData};

    // After
    use mujoco_rs::prelude::{MjModel, MjData};

.. code-block:: rust

    // Before
    use mujoco_rs::prelude::*;
    fn print_qpos(view: &MjJointDataView) { println!("{:?}", &view.qpos[..]); }

    // After
    use mujoco_rs::wrappers::mj_data::MjJointDataView;
    use mujoco_rs::prelude::*;
    fn print_qpos(view: &MjJointDataView) { println!("{:?}", &view.qpos[..]); }


Due to Rust's limits, we can't deprecate imports without causing breaking changes.
Specifically, the following circumstances will now result in a compiler error
(a ``pub use`` glob counts as a glob import):

- Using a deprecated name while its owning module is also glob-imported. The name is then ambiguous.

  .. code-block:: rust

      // Before
      use mujoco_rs::wrappers::mj_data::*;
      use mujoco_rs::prelude::*;
      let kind = MjtConstraint::mjCNSTR_EQUALITY;  // error: `MjtConstraint` is ambiguous

      // After
      use mujoco_rs::wrappers::mj_data::MjtConstraint;
      use mujoco_rs::prelude::*;
      let kind = MjtConstraint::mjCNSTR_EQUALITY;

- Using ``MjModel``, ``MjData`` or ``MjSpec`` while both :docs-rs:`mujoco_rs::wrappers` and the prelude are
  glob-imported. Remove the glob import of :docs-rs:`mujoco_rs::wrappers`:

  .. code-block:: rust

      // Before
      use mujoco_rs::wrappers::*;
      use mujoco_rs::prelude::*;
      let model = MjModel::from_xml("model.xml").unwrap();  // error: `MjModel` is ambiguous

      // After
      use mujoco_rs::prelude::*;
      let model = MjModel::from_xml("model.xml").unwrap();

- Glob-importing both a parent module and the prelude (or :docs-rs:`mujoco_rs::wrappers`), when the
  parent already imports the same name. This is common in test modules. Remove the second glob import:

  .. code-block:: rust

      use mujoco_rs::wrappers::mj_data::MjJointDataView;
      use mujoco_rs::prelude::*;

      // Before
      mod tests {
          use super::*;
          use mujoco_rs::prelude::*;
          fn check(view: &MjJointDataView) {}  // error: `MjJointDataView` is ambiguous
      }

      // After
      mod tests {
          use super::*;
          fn check(view: &MjJointDataView) {}
      }

- Importing the variants of an enum through its deprecated path. Use the path of the owning module:

  .. code-block:: rust

      // Before
      use mujoco_rs::prelude::MjVfsError::*;  // error: unresolved import

      // After
      use mujoco_rs::error::MjVfsError::*;
