========================
MuJoCo-rs vs MuJoCo
========================

.. |mj_data| replace:: :docs-rs:`~mujoco_rs::wrappers::mj_data::<struct>MjData`
.. |mj_model| replace:: :docs-rs:`~mujoco_rs::wrappers::mj_model::<struct>MjModel`

MuJoCo-rs tries to follow MuJoCo's API with a few exceptions that make it more Rust-idiomatic,
safer, and easier to use.

For example, this is how loading a model and running a simulation looks like in both:

.. tab-set::

    .. tab-item:: MuJoCo-rs

        .. code-block:: rust

            use mujoco_rs::prelude::*;

            fn main() {
                let model = MjModel::from_xml("model.xml").expect("could not load the model");
                let mut data = MjData::new(&model);

                for _ in 0..1000 {
                    data.step();
                }
            }  // data and model are freed automatically

    .. tab-item:: MuJoCo (C)

        .. code-block:: c

            #include <stdio.h>
            #include <mujoco/mujoco.h>

            int main(void) {
                mjModel* model;
                mjData* data;
                char error[1000];

                model = mj_loadXML("model.xml", NULL, error, sizeof(error));

                if (!model) {
                    printf("model could not be loaded: %s\n", error);
                    return 1;
                }

                data = mj_makeData(model);

                for (int i = 0; i < 1000; i++) {
                    mj_step(model, data);
                }

                mj_deleteData(data);
                mj_deleteModel(model);
                return 0;
            }

Methods
====================
One of the changes from the MuJoCo C API is methods.
Since most MuJoCo functions directly correspond to some struct, we turned those functions into
methods on appropriate structs, while leaving the more general functions wrapped in idiomatic Rust function wrappers.

For example, the function :docs-rs:`~~mujoco_rs::mujoco_c::<fn>mj_loadXML` is replaced with the method
:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>from_xml`, while the more general
function :docs-rs:`~~mujoco_rs::mujoco_c::<fn>mju_rayGeom` is replaced with
:docs-rs:`~~mujoco_rs::wrappers::fun::utility::<fn>mju_ray_geom`.

Structs
====================
Most of MuJoCo's structs are plain data structs. In Rust, we mostly keep them as-is, renaming them to PascalCase.
Structs with heap-allocated data are wrapped in safe Rust types that automatically manage memory and provide safe attribute access.
This means that functions like :docs-rs:`~~mujoco_rs::mujoco_c::<fn>mj_deleteData` and
:docs-rs:`~~mujoco_rs::mujoco_c::<fn>mj_deleteModel` don't need to be called.

Attributes that are not directly exposed can be accessed via ``.ffi()`` and
``unsafe`` ``.ffi_mut()`` methods.
For more details, see :ref:`interface_c_api`.

Additionally, |mj_data| and |mj_model| provide :ref:`attribute_views` to specific item types (joint, body, geom, etc.).

Model ownership
====================
In MuJoCo, most functions that work with ``mjData`` also require ``mjModel`` as a parameter.
The user must make sure that the two belong together.
In MuJoCo-rs, |mj_data| owns or borrows the model itself, thus its methods don't need
the model as a parameter.

The model can be passed to |mj_data| as a reference (``&MjModel``) or inside a container, such as ``Box<MjModel>``
and ``Arc<MjModel>`` (see :ref:`basic_sim`). For changing the model after |mj_data| was already created,
methods like :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>set_model_opt` and
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>swap_model` exist.
For more details, see :ref:`changing_model_parameters`.

Error handling
====================
MuJoCo reports errors in different ways, for example through error buffers, return codes and null pointers.
In MuJoCo-rs, these are mostly replaced with ``Result``, containing one of the error types
inside the :docs-rs:`mujoco_rs::error` module.

Some methods come in pairs, where one panics on failure and the other one, prefixed with ``try_``, returns ``Result``.
For example, ``swap_model`` panics when the new model is not compatible, while
:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>try_swap_model` returns an error.

Safety
====================
MuJoCo-rs tries to make things as safe as possible, mostly even at compile-time. Compared to the MuJoCo C API,
this means:

- some ``int`` parameters and fields are replaced with proper enums;
- things that would be too hard to properly check are marked as ``unsafe``;
- some invalid values are detected, in which case methods either return ``Result`` or panic;
- some pipeline-stage methods inside |mj_data| panic when a prior stage was not computed;
- most safe methods that combine items created from different models check that the models are compatible.

For more details, including what we cannot guarantee, see :ref:`safety`.
