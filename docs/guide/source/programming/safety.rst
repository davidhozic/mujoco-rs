.. _safety:

========================
Safety
========================

.. |mj_data| replace:: :docs-rs:`~mujoco_rs::wrappers::mj_data::<struct>MjData`

.. |mj_model| replace:: :docs-rs:`~mujoco_rs::wrappers::mj_model::<struct>MjModel`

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

Approaches to improving safety
==============================
The measures we apply for improving safety are:

- **Proper types:** We try to ensure the type-checker catches any invalid values by using proper types
  (even if MuJoCo internally uses different types --- e.g., we replace some ``int`` fields with proper enums).
  Methods that MuJoCo does not support on some item are also not available on that item. For example,
  an item inside a default class can't be given a name.
- **Lifetimes and ownership:** We also try to prevent issues related to lifetimes, uses-after-free, etc..
  We do the latter by using proper wrappers, sister types, zero-sized handles, etc.
- **Thread safety:** Types are ``Send`` and ``Sync`` only when MuJoCo allows it. For example,
  :docs-rs:`~mujoco_rs::wrappers::mj_editing::<struct>MjSpec` is neither (see :ref:`model_editing_send`),
  while |mj_data| depends on the type that holds the model.
- **Private attributes:** Attributes that could break memory safety (e.g., raw pointers) are mostly not public.
  They are available through methods instead.
- **Unsafe methods:** Things that would be too hard to properly check and maintain are
  usually marked as ``unsafe`` with ``# Safety`` comments written in their docstrings. Examples are arrays whose
  values MuJoCo uses as indices without checking them
  (:docs-rs:`~~mujoco_rs::wrappers::mj_model::<struct>MjModel::<method>geom_bodyid_mut`) and arrays that MuJoCo
  leaves uninitialized until some pipeline stage
  (:docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>efc_D`).
- **Runtime checks:** For very specific, easy-to-maintain and runtime-check-cheap things, we perform extra checks
  and either return ``Result`` or perform an assert (which panics when invalid) otherwise.
  One example of the latter would be pipeline-stage methods inside |mj_data|, some of which require a prior stage
  to be computed. Another example are methods that combine items created from different models (e.g.,
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>swap_model` and :ref:`attribute_views`),
  which compare the :docs-rs:`~mujoco_rs::wrappers::mj_model::<struct>MjModelLayout` of both models.
- **Automatic recomputation:** When a change would leave old results in an incompatible form, we recompute them.
  For example, :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>set_model_opt` calls
  :docs-rs:`~~mujoco_rs::wrappers::mj_data::<struct>MjData::<method>forward` when the ``jacobian``
  option or the friction cone changes, when the integrator changes from or to discrete, or when sleep becomes enabled.
- **Version check:** Loading a model or creating a specification panics when the linked MuJoCo version does not
  match the version MuJoCo-rs was built for.

Bugs inside MuJoCo
==============================
MuJoCo (the C/C++ library) might contain bugs of its own. This also contains safety bugs.
One class of such bugs is parameter validation. Because it would be incredibly hard to do
and properly maintain, not to even mention performance implications, we tend to avoid handling
issues that we believe to be MuJoCo bugs. In any case, MuJoCo's team constantly releases updates
that add these checks into the MuJoCo library itself, thus confirming these are actual bugs
by their standards too.

Your responsibility
==============================
When calling an ``unsafe`` method, you must follow the requirements written in the ``# Safety`` section
of its docstring. This includes the ``.ffi_mut()`` methods of |mj_data|, |mj_model| and other wrappers,
which bypass the measures above (see :ref:`interface_c_api`).

Reporting
==============================
If you discover a safety issue, that should be trivial to fix, please create a new
`issue <https://github.com/davidhozic/mujoco-rs/issues>`__ requesting a fix.
Alternatively, you may open a pull request, however, please be aware that we do not accept vibe-coded
contributions.

Before reporting bugs in MuJoCo-rs, also consider whether that is something MuJoCo itself should fix.
For example, this could be validating values of a parameter to a MJCF construct (e.g., ``condim`` in ``<geom/>``).
If the answer to the question of whether MuJoCo itself could fix this is yes, please create a new issue at the
`MuJoCo repository <https://github.com/google-deepmind/mujoco/issues>`__ instead.
