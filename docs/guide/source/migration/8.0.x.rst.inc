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
   * - ``try_add_*`` of ``MjSpec`` and ``MjsBody``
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
