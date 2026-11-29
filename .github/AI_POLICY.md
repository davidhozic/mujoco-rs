# GenAI policy
This project does generally not allow LLM-written or other type of generative AI contributions,
even if reviewed by a human.

The exception are one or two line fixes that are trivially verifiable by looking solely at the pull-request.

Use of other tools, that technically match the definition of "AI"
(e.g., language server automatic imports) are permitted.

This policy applies for all types of contributions, including (but not limited to)
pull-requests, discussions and issues.

## Existing use of LLMs inside MuJoCo-rs
This project is initially 100% human-written. LLMs are used within this repository only in the
following ways:

- Review:

  - general review.
  - search for logical bugs, safety holes and other types of issues.
  - edge case and security testing.

- Limited generation:

  - Merging results of [mujoco-rs-utils](https://github.com/davidhozic/mujoco-rs-utils)
  (a tool for deterministic generation of Rust code from MuJoCo's C code). Specifically, struct-field properties
  (e.g., of `MjModel`) cannot be fully inferred from C types.
  - (Rarely) replication of a new pattern that cannot be packed into a common function, trait, etc.,
    but is the same enough that would otherwise only be copy-pasting and simple editing
    (NO LOGIC GENERATION FROM SCRATCH).
  - Simple documentation fixes after review and limited changelog generation.
    The latter is **manually rewritten** afterwards.


Prior LLM use includes generation of macro invocations for fields of MjModel inside viewer's UI
(e.g., in the Visualization tab and *some* other tabs, where there is a lot of copy paste logic from documentation,
but without everything easily inferable from C code alone). This was vetted and edited line-by-line afterwards.

WE DO NOT PERMIT OR DO GENERATION OF LOGIC THAT A HUMAN DID NOT THINK OF AND INITIALLY WROTE ON THEIR OWN EXACTLY.
Code from ideas and general directions are not counted as logic by our standards (they count as pure LLM contributions).
This way, maintainability, knowledge, thinking skills, etc., are preserved and improved,
while simultaneously improving quality and somewhat also velocity.
