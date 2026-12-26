========================
MuJoCo-rs vs MuJoCo
========================

MuJoCo-rs tries to follow MuJoCo's API with a few exceptions that make it more Rust-idiomatic,
safer, and easier to use.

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

Attributes that are not directly exposed can be accessed via ``.ffi()`` and
``unsafe`` ``.ffi_mut()`` methods.
For more details, see :ref:`interface_c_api`.

Additionally, :docs-rs:`~mujoco_rs::wrappers::mj_data::<struct>MjData` and
:docs-rs:`~mujoco_rs::wrappers::mj_model::<struct>MjModel` provide :ref:`attribute_views` to specific
item types (joint, body, geom, etc.).

Safety
====================
While MuJoCo-rs tries to make things as safe as possible, mostly even at compile-time, we **cannot guarantee
100% safety**. There are many reasons for this:

- we cannot track all edge-cases and unwritten requirements MuJoCo has, at least not quickly enough with MuJoCo's
  releases coming out every two weeks;
- some locations would require extensive checks that would impair runtime performance significantly
  (e.g., validating MjSpec fully --- this can slowdown loops that re-compile the specification for
  domain randomization purposes);
- MuJoCo itself is written in C and C++, meaning bugs inside MuJoCo can break the guarantees of a
  safe Rust method;
- MuJoCo treats some failures as fatal and ends the process, which we cannot always turn
  into a Rust error or a panic;
- MuJoCo can run code that is outside our control, such as engine plugins and C callbacks;
- etc.

Reporting
----------------------
If you discover a safety issue, that should be trivial to fix, please create a new
`issue <https://github.com/davidhozic/mujoco-rs/issues>`__ requesting a fix.
Alternatively, you may open a pull request, however, please be aware that we do not accept vibe-coded
contributions.

Before reporting bugs in MuJoCo-rs, also consider whether that is something MuJoCo itself should fix.
For example, this could be validating values of a parameter to a MJCF construct (e.g., ``condim`` in ``<geom/>``).
If the answer to the question of whether MuJoCo itself could fix this is yes, please create a new issue at the
`MuJoCo repository <https://github.com/google-deepmind/mujoco/issues>`__ instead.
