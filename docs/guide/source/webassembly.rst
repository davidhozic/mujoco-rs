.. _webassembly_build:

=============================
WebAssembly (Emscripten)
=============================

MuJoCo-rs can be compiled to `WebAssembly <https://webassembly.org/>`_ via
`Emscripten <https://emscripten.org/>`_, allowing simulations to run under Node.js.
**Rendering and visualization are not currently supported --- only headless (physics-only) execution is available.**

.. note::

    Only the ``wasm32-unknown-emscripten`` Rust target is supported.
    Rendering and visualization features are **not** available for this target.


.. _wasm_prerequisites:

Additional prerequisites for MuJoCo-rs
========================================

In addition to the emsdk prerequisites described in MuJoCo's
`WebAssembly bindings README
<https://github.com/google-deepmind/mujoco/blob/4.2.0/wasm/README.md#prerequisites>`_,
which pins emsdk 4.0.10, you need:

1. **Rust wasm32-unknown-emscripten target**

   ::

       rustup target add wasm32-unknown-emscripten

2. **MuJoCo-rs repository with the submodule** (if not already done during
   installation):

   ::

       git submodule update --init --recursive

.. note::

    Emscripten's tools (``emcc``, ``emcmake``, ...) must be on your ``PATH`` before building.
    After installing emsdk, activate it in each shell session with
    ``source /path/to/emsdk/emsdk_env.sh`` (see the
    `emsdk documentation <https://emscripten.org/docs/getting_started/downloads.html>`_).
    Without this step the ``emcmake`` commands below fail with "command not found".


.. _wasm_building:

Building MuJoCo
=============================

Use either the ``mujoco/`` submodule (already initialized in the MuJoCo-rs
repository) or a fresh clone of the official MuJoCo |MUJOCO_VERSION| release as the
source directory.  The official unmodified tag is sufficient for WASM --- the
submodule patches are only required for native/C++ features.

To clone the official release:

::

    git clone https://github.com/google-deepmind/mujoco.git --branch 4.2.0 --depth 1

Then build (replace ``mujoco`` with the path to whichever source you chose):

::

    emcmake cmake -S mujoco -B mujoco/build/wasm
    EMCC_CFLAGS="-fwasm-exceptions" cmake --build mujoco/build/wasm --target mujoco --parallel

``EMCC_CFLAGS="-fwasm-exceptions"`` is required because MuJoCo's ``CMakeLists.txt``
injects ``-fexceptions``, which generates JS-only ``emscripten_longjmp`` calls that are
incompatible with the Rust side.  ``-fwasm-exceptions`` overrides it (last flag wins)
and switches to native WebAssembly exception handling, keeping the ABI consistent with
the Rust crate.

The static archive is written to ``mujoco/build/wasm/lib/libmujoco.a``.


.. _wasm_rust_build:

Building the Rust crate
=============================

Point ``MUJOCO_STATIC_LINK_DIR`` at the ``lib/`` directory and build with the
Emscripten target.  ``EMCC_CFLAGS`` must match the flag used when building MuJoCo
(see :ref:`wasm_building` for the explanation).


::

    WASM_LINK_FLAGS="-C link-arg=-lccd -C link-arg=-lqhullstatic_r -C link-arg=-ltinyxml2 -C link-arg=-lminiz"
    WASM_LINK_FLAGS="$WASM_LINK_FLAGS -C link-arg=-Wl,--allow-multiple-definition -C link-arg=-Wl,--whole-archive"
    WASM_LINK_FLAGS="$WASM_LINK_FLAGS -C link-arg=$(realpath mujoco/build/wasm/lib)/libmujoco.a"
    WASM_LINK_FLAGS="$WASM_LINK_FLAGS -C link-arg=-Wl,--no-whole-archive"
    EMCC_CFLAGS="-fwasm-exceptions -sDEFAULT_TO_CXX" \
        MUJOCO_STATIC_LINK_DIR=$(realpath mujoco/build/wasm/lib) \
        RUSTFLAGS="$WASM_LINK_FLAGS" \
        cargo build --example basic --target wasm32-unknown-emscripten

Cargo produces two output artifacts inside
``target/wasm32-unknown-emscripten/debug/examples/``:

- ``basic.js`` --- Emscripten JS glue / loader
- ``basic.wasm`` --- the compiled WebAssembly module


.. _wasm_memory:

Memory limits
=================================

The Emscripten WASM heap defaults to 16 MB.  Complex models (e.g. many geoms,
tendons, or connected bodies) can exceed this limit during ``mj_compile()``.
The compilation thus fails, with the error message ``"Could not allocate memory"``, which
:docs-rs:`~~mujoco_rs::wrappers::mj_editing::<struct>MjSpec::<method>compile` returns as
:docs-rs:`~~mujoco_rs::error::<enum>MjEditError::<variant>CompileFailed`.  Add
``-sALLOW_MEMORY_GROWTH=1`` as a linker argument via ``RUSTFLAGS``:

::

    EMCC_CFLAGS="-fwasm-exceptions -sDEFAULT_TO_CXX" \
        MUJOCO_STATIC_LINK_DIR=$(realpath mujoco/build/wasm/lib) \
        RUSTFLAGS="$WASM_LINK_FLAGS -C link-arg=-sALLOW_MEMORY_GROWTH=1" \
        cargo build --example <your_example> --target wasm32-unknown-emscripten

The stack defaults to 64 KB, which a long chain of nested bodies can exceed.
Add the following flag to raise the stack size: ``-C link-arg=-sSTACK_SIZE=1MB``.


.. _wasm_running:

Running
=============================

Use the Node.js binary bundled with emsdk, or any compatible Node.js >= 17:

::

    NODE_BIN="$(command -v node 2>/dev/null \
        || echo '/path/to/emsdk/node/<version>/bin/node')"
    "$NODE_BIN" target/wasm32-unknown-emscripten/debug/examples/basic.js

Replace ``<version>`` with the directory name found under
``/path/to/emsdk/node/`` (e.g. ``22.16.0_64bit``).

Expected output: ``Step 0`` through ``Step 999``.


Running in a browser
=============================

The repository ships a small browser runner at ``assets/wasm_examples.html``. Copy it next to
the compiled artifacts as ``index.html``, then serve that directory:

::

    cp assets/wasm_examples.html \
        target/wasm32-unknown-emscripten/debug/examples/index.html
    python3 -m http.server 8080 --bind 127.0.0.1 \
        --directory target/wasm32-unknown-emscripten/debug/examples

Open http://127.0.0.1:8080/ and start the ``basic`` example from the page. Reload the page
between two runs, because the button stays disabled after the program ends.
