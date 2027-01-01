.. _scene_drawing:

=====================
Custom visualization
=====================

.. |mjv_geom| replace:: :docs-rs:`~mujoco_rs::wrappers::mj_visualization::<type>MjvGeom`


Aside from the true simulation state, MuJoCo provides ways to draw additional 3D geometries (geoms)
onto an existing 3D scene.

.. note::

    Custom visualization requires the ``viewer`` (or ``viewer-ui``), ``renderer``, or ``cpp-viewer`` Cargo feature to be enabled.

In MuJoCo-rs, drawing is done through a ``Vec`` of |mjv_geom|.
There are three things that accept custom visual-only geoms:

- :ref:`mj_rust_viewer` (:docs-rs:`~~mujoco_rs::viewer::<struct>ViewerSharedState::<method>user_geoms_mut`).
- :ref:`mj_renderer` (:docs-rs:`~~mujoco_rs::renderer::<struct>Renderer::<method>user_geoms_mut`).
- :ref:`mj_cpp_viewer` (:docs-rs:`~~mujoco_rs::cpp_viewer::<struct>MjCppViewerSharedState::<method>user_geoms_mut`).


Drawing to a scene
===================
To draw custom geoms to a scene inside a viewer or a renderer, applications typically clear the ``Vec``,
which removes all the existing geoms, and then push new geoms to it.

.. note::

        The Rust viewer and the renderer skip the geoms that don't fit in the scene and log a warning once.
        Increase the configured user-geom capacity if you hit this limit.

.. warning::

        The Rust viewer and the renderer return an error at render when a geom is not valid for the model.
        See :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<struct>MjvScene::<method>copy_user_geoms`
        for the conditions.
        ``MjvGeom::default()`` sets all ids to ``-1`` (none).

This :gh-example:`example <visualization/viewer/drawing_scene_viewer.rs>` shows how to draw a line between two balls.

In the example, we start drawing by first obtaining a mutable reference to the user geoms and clearing
them, as they are otherwise preserved between syncs:


.. code-block:: rust

    viewer.with_state_lock(|mut state_lock| {
        let geoms = state_lock.user_geoms_mut();  // obtain a mutable reference to the user geoms.
        geoms.clear();  // clear existing geoms
    }).unwrap();

We then initialize a new geom. We make it a line (``MjtGeom::mjGEOM_LINE``) and give it a pure white
color (``[1.0, 1.0, 1.0, 1.0]``). We leave other fields at their defaults, as they are not needed
at this stage.


.. code-block:: rust
    :emphasize-lines: 8-12

    use mujoco_rs::wrappers::mj_visualization::MjvGeom;
    use mujoco_rs::wrappers::mj_model::MjtGeom;

    viewer.with_state_lock(|mut state_lock| {
        let geoms = state_lock.user_geoms_mut();  // obtain a mutable reference to the user geoms.
        geoms.clear();  // clear existing geoms

        let mut new_geom = MjvGeom {
            type_: MjtGeom::mjGEOM_LINE as i32,  // type of geom to draw.
            rgba: [1.0, 1.0, 1.0, 1.0],  // color: pure white.
            ..Default::default()
        };
    }).unwrap();


In the above snippet, defining the remaining fields and pushing the geom would work, making this the final step.
However, we would need to know their correct values.
We obtain the needed values using :docs-rs:`~~mujoco_rs::wrappers::mj_visualization::<type>MjvGeom::<method>connect`,
which calculates the values to result in the geom pointing from one point to another.


.. code-block:: rust
    :emphasize-lines: 20-28

    use mujoco_rs::wrappers::mj_visualization::MjvGeom;
    use mujoco_rs::wrappers::mj_model::MjtGeom;

    viewer.with_state_lock(|mut state_lock| {
        let geoms = state_lock.user_geoms_mut();  // obtain a mutable reference to the user geoms.
        geoms.clear();  // clear existing geoms

        let mut new_geom = MjvGeom {
            type_: MjtGeom::mjGEOM_LINE as i32,  // type of geom to draw.
            rgba: [1.0, 1.0, 1.0, 1.0],  // color: pure white.
            ..Default::default()
        };

        /* Read X, Y and Z coordinates of both balls. */
        let ball1_position = ball1_joint_info.view(&data).qpos[..3]
            .try_into().unwrap();
        let ball2_position = ball2_joint_info.view(&data).qpos[..3]
            .try_into().unwrap();

        /* Modify the visual geom's position, orientation and length, to connect the balls */
        new_geom.connect(
            1.0,            // width
            ball1_position, // from
            ball2_position  // to
        );

        /* Add the line to the user geoms */
        geoms.push(new_geom);
    }).unwrap();


The following image shows the result of the above :gh-example:`example <visualization/viewer/drawing_scene_viewer.rs>`.

.. image:: ../../img/visualization-example.png

