---
name: safety
description: Adversarial multi-agent soundness audit of the mujoco-rs SAFE API surface -- memory safety, thread safety (every unsafe impl Send/Sync), &self vs &mut self mutability, and lifetime/variance correctness, restricted to defects reachable from 100% safe code. Produces a single self-contained HTML report. Use when asked to audit/check the crate for unsoundness or undefined behavior reachable from safe code. Distinct from /verify (which covers stride/length-field/type correctness).
---

# Safety & Soundness Audit (Claude Code only)

Obey **all** files in `.claude/rules/` at all times. Re-read them after any context compaction.

## Ground rules (non-negotiable scope)

- **`src/` only.** Audit the safe Rust wrapper. `mujoco/src/**` C/C++ is read *only* to confirm
  a mechanism, never reported as a finding.
- **Reachable from 100% SAFE code only.** The safe API must never cause UB for any safe input.
  Anything only reachable through an `unsafe fn` or an `unsafe` block the *caller* must write is
  out of scope, unless it is always a bug/UB -- regardless of how the user uses it.
  The safe/unsafe tier is the dividing line.
- **Stride/length/type correctness is OUT of scope** -- that is `/verify`'s job. Do not duplicate
  it.
- **The audit is read-only.** No source files, tests, or docs are modified as part of the audit.
  The outputs are the HTML report and the repro examples (see "Repro examples"). Fixes, changelog
  entries, and regression guards are out of scope -- the audit just identifies and documents
  findings.

## The four dimensions

1. **Memory safety / UB** -- OOB read/write reachable from safe code; invalid transmute / invalid
   enum discriminant (e.g. `force_cast` of unchecked C `int*` into a fieldless `#[repr]` enum);
   use-after-free; uninitialized/stale reads; integer-overflow-driven OOB (e.g. `w*h*3` usize
   overflow defeating a buffer check); mis-sized buffers handed to C; `len() as i32` truncation.
   **For enum/discriminant casts specifically:** only flag if a safe-code caller can supply or
   mutate the integer value that is later cast to the enum (e.g. via a public integer setter on
   the same field). If the integer is written exclusively by MuJoCo internals and the safe API
   exposes no setter for it, the user cannot produce an invalid discriminant through safe code
   and the cast is out of scope.
2. **Thread safety** -- examine **every** `unsafe impl Send` and `unsafe impl Sync` in `src/`
   (`rg "unsafe impl (Send|Sync)" src/`). For each, decide whether the assertion is actually
   sound, then hunt for a SAFE-code path that turns an unsound impl into a data race. The classic
   pattern here: a *lending* iterator whose `type Item = &'a mut T` is tied to the iterator's
   lifetime (not to `next()`'s `&mut self`), so `collect()` yields many simultaneously-live
   `&mut` handles; if the handle is `Send`, those move to different threads and race on shared
   C++ state.
3. **`&self` vs `&mut self` mutability** -- if the wrapped C/C++ call mutates the item or shared
   model-global state, the method MUST take `&mut self`. A `&self` method that drives C-side
   mutation is a soundness bug: it breaks `&` aliasing guarantees and any `Sync` assumption.
4. **Lifetimes / variance** -- every child handle must carry its parent's lifetime (a child must
   not outlive its parent -> no use-after-free), and variance must be sound. Confirm conditional
   impls (e.g. `MjData<M>: Send/Sync` conditional on `M`) are correct.

## Methodology -- adversarial multi-agent (drive with the `Workflow` tool)

### Phase 0 -- Recon & task list (inline, before any fan-out)
1. Read `src/util.rs` (all macros) and glob + read `src/wrappers/**/*.rs`.
2. Enumerate every `unsafe impl Send`/`Sync` site, every lending/mutable iterator, and every
   element-handle type (e.g. the `mjs_struct!`-generated `Mjs*` aliases).
3. Record the MuJoCo build env for later compile checks (see "Build env" below).

### Phase 1 -- FINDERS (parallel `agent()` calls, structured output)
**Derive the finder categories yourself from Phase 0 recon -- do NOT just reuse a fixed
(dimension x subsystem) grid.** A `(dimension x subsystem)` split is one valid decomposition,
but the main agent should think about what this codebase actually exposes and invent finder
cells that cut across the surface in *complementary* ways. Categories worth deriving (illustrative,
not exhaustive): ownership / `Drop` ordering / `Clone` / double-free; panic-unwind across the FFI
boundary; global callback / plugin function-pointer registration; macro-generated safe code (audit
the *expanded* output of `getter_setter!`, `array_slice_dyn!`, `view_creator!`, etc.); shared-model
aliasing across multiple `MjData`; resource / IO / string-buffer handling; plus the classic
per-subsystem memory sweeps. Aim for cells that minimize overlap and maximize coverage of the
specific risks this code presents -- if you run the audit more than once, vary the decomposition
so successive runs explore different angles.

Each finder reads `src/` **and** the relevant `mujoco/include/` headers and `mujoco/src/` C++
source to confirm any claimed C/C++ behavior. Whatever categories you derive, **always** include
three specialists: a **thread-safety** finder that walks *every* `Send`/`Sync` site, a
**mutability** finder hunting `&self` methods that drive C-side mutation, and a
**lifetime/variance** finder. Each returns structured candidates: `{ dimension, location
(file:line), mechanism, safe_code_trigger, severity, reachable_from_safe }`.

**Every finder must read the actual C/C++ source** before claiming that a C function mutates
state, performs an unchecked access, or does anything else relevant to the finding. Citing a
function name without reading its implementation is not sufficient. If the C/C++ source was
not read, the candidate must be dropped.

Follow the chain in the C code. Check also what the value affects (flags, counts, sizes, sparsity, poses, fields that C
derives from it), and if those affected values can cause UB or an access out of bounds.

**Not a finding:**
- A MuJoCo bug that plain C or C++ code also has, or a parameter check that MuJoCo itself misses. List it separately,
  so that it can be reported upstream.
- A controlled stop with `mjERROR`.
- A fault that needs an MJB file whose bytes were edited by hand. A model that compiles from XML does count.

### Phase 2 -- TRIAGE / DEDUP (barrier)
Collect all candidates; dedupe by location+mechanism; drop out-of-scope items
(unsafe-only-reachable; stride/length/type).
The classify step after Phase 3 assigns the origin section (A or B, see the Deliverable).

### Phase 3 -- ADVERSARIAL VERIFICATION (pipeline, per surviving candidate)
Give the candidates of each finder cell to four agents:
- Two provers and two disprovers work separately. None of them sees the answer of another. A prover must reproduce
  the finding with its own code. A disprover must refute it with its own code.
- A finding is confirmed only when all four agree that it is real, and rejected only when all four agree that it
  is not. If they disagree, or if a vote is missing, the main agent checks it with its own program and its own
  reading of the C code.
- Each reproduction needs a control: a similar case that must pass, and that passes.
- Reject a finding by a run, not by reasoning alone. A finding without a reproduction is "unproved": do not keep it,
  and do not use it to reject another one. Compile-level evidence counts for a type-level claim.
- The disprovers try to *prove that the issue is NOT reachable from safe code*. The provers build the mechanism from
  scratch, without the notes of the finder.

Apply the same C/C++ citation rule from Phase 1: read the source, cite file:line, or drop the claim.

For thread-safety and other type-level claims, settle disputes with **compile-level evidence**:
- a minimal **standalone repro** that mirrors the pattern (compile + run), and
- a **real-crate `cargo check` probe** (a throwaway example/test) proving the offending code
  type-checks against the *real* types -- e.g. that
  `body.geom_iter_mut(true).collect::<Vec<&mut MjsGeom>>()` followed by `thread::scope` spawning
  per-handle compiles, and that `&mut MjsGeom: Send`.
Name throwaway probes `examples/repro_tmpcheck_<tag>.rs` and delete them afterward.

### Phase 4 -- COMPLETENESS CRITIC
A final agent asks: "which dimension / module / `Send`-`Sync` site / claim was not covered or not
verified?" Each gap becomes another finder round. Loop until a round produces no new candidates.

Severities: Critical / High / Medium / Low / Uncertain.
Statuses (exactly four -- do not invent others; there is NO "Accepted"):

| Status | When to use | Assignment rule |
|---|---|---|
| **Open** | Confirmed, not yet fixed | everything else |
| **Defer (MuJoCo)** | Upstream bug from the separate list; unfixable in the Rust wrapper alone | root cause is in MuJoCo C/C++ |
| **Open (latent)** | Real bug, not practically triggerable today | requires e.g. >2^31 elements or similar |
| **Fixed** | Fix was applied outside this skill run | only when the fix already exists in the codebase |

## Build env for compile-level verification

`cargo check`/build run `build.rs`, which must discover MuJoCo. Use the absolute env-var path so
the pinned-version pkg-config check is bypassed (`cargo check` does not link, so a version
mismatch is irrelevant):

```bash
export MUJOCO_DYNAMIC_LINK_DIR="$(realpath mujoco-3.9.0/lib)"
export LD_LIBRARY_PATH="$MUJOCO_DYNAMIC_LINK_DIR"
```

(See the `build` and `run-example` skills.) Use `cargo check` for type-level probes; only
`cargo build`/`run` when demonstrating a runtime crash.

## Repro examples

Write one runnable reproduction example per confirmed finding, after the IDs are final. The user
keeps and runs them, so do not delete them.

1. Make sure `.git/info/excludes` contains `/examples/repro_*.rs`. If it does not, append it with a comment
   that marks it temporary ("remove before commit"), and tell the user.
2. Write `examples/repro_safety_<ID>.rs` (`<ID>` is `S1`, `S2`, ...). Use the public crate API
   (`use mujoco_rs::prelude::*`, an inline MJCF model). Do not register it in `Cargo.toml`; Cargo
   discovers it.
3. Start the file with a `//!` header: the ID, the problem in one line, the exact run command (env
   vars and `--features`), and the expected symptom.
   For a thread or type-level finding, also write `examples/repro_safety_<ID>_standalone.rs`: a
   program without the crate that mirrors the pattern and shows the UB under Miri.
4. `cargo check --example repro_safety_<ID>` must pass. Run it with `timeout 60` when this machine
   can, and record the result.
5. Add a `Repro:` field (file and run command) to each detail entry of the report.

Only `repro_safety_<ID>*.rs` files stay in `examples/`. Name any intermediate probe
`examples/repro_tmpcheck_<tag>.rs` and delete it after use. Move any other leftover probe to
`~/.cache/mujoco-rs-results/<agent>-<task>/`.

## Deliverable -- a single self-contained HTML report

Write/overwrite `mujoco-rs-memory-safety-audit.html` at the repo root.

**Scope: the current chat session.** The report accumulates findings across ALL `/safety` runs
within this chat. Findings fixed between runs stay in the report with status `fixed` -- they
are never silently removed. Do NOT carry over findings from a prior chat.

Concretely:
- Do **not** read the on-disk HTML file to repopulate findings -- it belongs to a prior chat
  and must be discarded entirely.
- If `/safety` was already run earlier in this chat, the main loop (Claude) must pass those
  prior findings (including their current statuses) as `args` to the Workflow so the new run
  can merge with them: update statuses where fixes were applied, add any new confirmed findings.
- If this is the first `/safety` run in this chat, start with an empty finding list.
- If no new findings were confirmed, say so clearly. Do NOT back-fill with findings from prior
  chats or from memory.

The file must be self-contained (inline `<style>`), ASCII-only, and contain:

**Two origin sections.** Split both the compact list and the detail list into two sections, each
grouped by severity inside. Assign the origin when the finding is classified, not after the report.

- **A. Our wrappers / usage**: the defect is in our code. Examples: a wrong length or contract, a
  missing `(read = unsafe)` / `(mut = unsafe)` marking, an unsound `Send`/`Sync`, a viewer or
  renderer logic bug, a `build.rs` bug.
- **B. Inadequate MuJoCo checks**: MuJoCo accepts an invalid input or state without validation, and
  the guard must go into our wrapper. Examples: an `int` overflow in a size product, an unchecked
  index or format string, no stage-order check. Every `Defer (MuJoCo)` finding goes here.

Headings: `1A. Compact list: Our wrappers / usage`, `1B. Compact list: Inadequate MuJoCo checks`,
`2A. Details: ...`, `2B. Details: ...`. Omit empty severity groups. Write "None." for an empty
section.

**No prose anywhere in the report**: no method note, no introduction, no paragraphs. Only the
lists below. Every description is a fragment of at most ~8 words.

1. **Compact list** (top of page) of all findings accumulated this chat, grouped by severity
   (`CRITICAL`, `HIGH`, `MEDIUM`, `LOW`, `UNCERTAIN`; omit empty groups). One line per finding:
   `ID  file:line  item: problem  [status]`. Each ID links to its detail entry. If no findings
   exist, the list is the single line "No findings confirmed in this session."

   ```
   HIGH
     S1  mj_rendering.rs:412  geoms_mut: matid unchecked -> OOB read     [open]
     S2  mj_data.rs:88        Send impl: no M: Send bound                [open]
   MEDIUM
     S3  mj_model.rs:1301     name(): &str outlives model                [fixed]
   ```

2. **Detail list** (below), one entry per finding, same order. Header line
   `ID  SEVERITY  dimension  status` (dimension: `mem` / `thread` / `mut` / `life`), then
   labeled fields, each at most one line except the code:

   ```
   S1  HIGH  mem  open
   Where:   src/wrappers/mj_rendering.rs:412 (MjvScene::geoms_mut)
   Problem: C indexes the material table with matid and does no bounds check.
   Trigger:
       scene.geoms_mut()[0].matid = 9999;
       renderer.render(&scene);   // OOB read in mjr_render
   Fix:     make geoms_mut an unsafe fn.
   ```

   `Trigger` is a minimal safe-code snippet. `Fix` describes a fix only; do NOT implement it.

3. **Observations**: one line each, `mujoco/src/...:line  fact`. Include ONLY items that were
   **actually verified against `mujoco/src/` or `mujoco/include/`** during this session.
   Unverified hypotheticals ("if X were to do Y...") are forbidden.
4. **Found sound**: one line each, `item  -> OK (reason fragment)`, inside a `details` element.

Styling: reproduce the same Claude aesthetic as `mujoco-rs-memory-safety-audit.html` -- ivory
canvas background, coral accent, warm near-black ink, Georgia serif headings. Render both lists
in a monospace font on white blocks, with the columns aligned. Color the severity group headings
(`sev-critical/high/medium/low/uncertain`) and the status tags (`st-open` / `st-fixed` /
`st-defer-mujoco` / `st-open-latent`).

## After the audit

Assign statuses using the table in Phase 4 -- do NOT pause to ask the user. Present the
compact list to the user verbatim, with no added prose. No interactive questions. Do NOT modify
any source files, tests, docs, or the changelog -- the audit is strictly read-only (the repro
examples are the only files it adds).
