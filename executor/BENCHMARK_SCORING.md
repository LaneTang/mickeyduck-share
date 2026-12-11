# Benchmark score provenance

The card runner reports `card_complete` when its own termination conditions pass. That is not an independent success label. In simulation, the private task scorer supplies `success` from simulator truth. For real episodes, an independent evaluator must verify the task criteria from physical measurements and observed stillness/contact/fall history. The operator takes those measurements; the evaluating agent records the evidence and verdict. The current real runner does not implement that evaluator and never promotes `card_complete` to `success`. Do not relabel an existing run solely because the card finished.

Reports trust the episode summary's outcome and metrics; they do not verify measurement provenance. Preserve original logs and attach independent evaluation evidence when implementing the real scorer. Real benchmark success remains unmeasured until that workflow is available.

Calls, tokens, falls and interventions are shown both as totals and means per completed test episode. Mean duration includes failures; median success duration includes only independently labelled successes. `time_s` currently measures wall-clock elapsed episode time, including planning. It is not simulation time; keep this distinction when comparing environments or compute speeds.

Final-error medians include all scored test episodes, including failures, and show sample counts. Missing measurements remain null rather than zero. For TASK_DESK_ARUCO, `final_range_m` is mouth-to-plane distance, with nominal target 0.20 m (allowed 0.15–0.25 m); the report computes absolute error from 0.20 m. Lateral and heading errors are absolute magnitudes relative to zero, in metres and radians. These fixed task targets must be updated if another task is introduced.
