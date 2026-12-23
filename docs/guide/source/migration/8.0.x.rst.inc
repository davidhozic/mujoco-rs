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
