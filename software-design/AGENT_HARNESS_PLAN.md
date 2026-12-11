# Agent harness: practice in sim → task card → execute on primitives → learn and benchmark

## Context
The duck's runtime already has the primitive layer (Pi `duck_executor`: stage/stand/walk/turn/look/nod/home/joint/relax
via the `/primitive` ROS action) and a sim stack for the first task (`mickeyduck-share/executor/`: `TASK_DESK_ARUCO.md`,
`sim_backend.py` with camera render + ArUco, `executor.py`, `run_trials.py`). What's missing is the **agent side** of the
Harness-VLA design (ARCHITECTURE.md §1b, §4): Claude Code practising a task in sim, turning a successful run into a
reusable **task card**, running that card on the real duck with few LLM calls, stepping in only when it fails, and
logging everything so global memory improves and we can show a **benchmark** in today's presentation/demo.
Usage is at 92 %: **Codex writes most code**; Claude specifies, reviews, and acts as the planner LLM in practice runs.

Task for today: `TASK_DESK_ARUCO.md` (walk to tag ID 1, stop 0.15–0.25 m in front, facing it, within 60 s).

## 1. One tool surface for sim and real
- `primitives` API identical in both: `stage(pose)`, `stand()`, `walk(speed, duration)`, `turn(angle)`, `look(yaw, pitch)`,
  `home()`, `stop()`; each returns the same compact JSON result (status, Δyaw, Δdistance estimate, tilt, fell, voltage).
- Sim backend implements it with the trained ONNX policy in MuJoCo (`sim_backend.py` + trial 6 export); real backend
  is a thin client of the `/primitive` action (extend `planner_client.py`).
- Observation per turn (both): `{tag: {seen, range_m, bearing_deg} | null, tof_m, yaw_deg, tilt_deg, last_result}` + an
  optional 512 px image. Sim ground truth only scores, never steers (task rule).

## 2. Practice mode (sim)
- `practice.py` runs N episodes from seeded random starts (task's start box, random heading); in each, the planner
  (Claude Code via a small CLI: `practice.py step '<primitive json>'` prints the next observation) picks one primitive
  per turn until success/fail/60 s.
- Every turn is logged (schema §6). A successful episode's trace is the raw material for a card.

## 3. Successful run → task card (coordinate translation)
- **Don't replay absolute commands.** Re-express each step in task-relative terms, using perception:
  tag pose from ArUco (camera frame) → body frame via neck FK (`camera_mount.py`) → `bearing`, `range`.
- Card = data-driven state machine (YAML), each state: `action` (primitive with args as formulas of the observation),
  `expect` (post-condition), `next`/`on_fail`:
  - `SEARCH`: `turn(±30°)` until `tag.seen` (max 12) → `ALIGN`
  - `ALIGN`: `turn(bearing)` expect `|bearing| < 10°` → `APPROACH`
  - `APPROACH`: `walk(v, clamp((range−0.20)/(v·k_walk), 0.5, 3))` expect `range` decreased → `ALIGN` or `FINAL` when `range < 0.35`
  - `FINAL`: `look(0, −20°)`; ToF stop at 0.20 m; expect still 2 s → `DONE`
- `k_walk` = real/commanded speed ratio and `k_turn` per policy = **per-model memory** (measured, not guessed).
- `compile_card.py` fills formulas/thresholds from ≥ 3 successful practice traces (median step sizes, tolerances);
  Claude reviews the card before it runs on the duck.

## 3a. How the card runs (no VLA)
- Mapping to the paper: their learned primitive is a frozen **VLA** (`VLA_ACT`); ours is the frozen **RL walking
  policy** inside `walk`/`turn`/`stand` (ARCHITECTURE.md §1). Nothing else is learned at run time.
- The card runner is a **plain deterministic program** (`card_runner.py`, on the Pi next to the executor): loop
  `observe → evaluate state's formulas → send one /primitive goal → wait for its result → check expect → next state`.
- Grounding uses **classic perception, not a VLM**: ArUco detection + solvePnP (camera), ToF range, IMU yaw. The paper
  needs a VLM in Flash mode only to find arbitrary objects; a fiducial tag doesn't. A VLM/LLM call is added only for
  targets without a detector (later) and for the escalation in §5.
- The 50 Hz loop (policy + safety) never waits on the card or the LLM; the card acts between primitives (~1 per 1–3 s).

## 3b. Practice layout ≠ test layout (re-grounding, as in Harness VLA §2.2, §4.1, App. memory)
- **Practice = bootstrapping phase:** reference layout(s), `RESET` allowed, generous budget. **Test = deployment
  phase:** held-out layouts/seeds, `RESET` disabled, short step budget. Only test runs count in the benchmark.
- **The card stores structure, not coordinates.** Recorded spatial args are "reference-scene bindings"; every target is
  stored **relative to a task object**, e.g. `goal = tag.pose ⊕ (0.20 m along the tag normal, facing −normal)`.
- **Re-grounding at test time, every turn:** detect tag ID → `solvePnP` with the calibrated intrinsics and 0.2065 m
  size → tag pose in camera → body frame through neck FK (`camera_mount.py`) → goal waypoint in the duck's frame →
  `turn(atan2(y, x))`, `walk(...)` toward the waypoint, final `turn` to face the tag normal. If the tag is moved or
  rotated, or the duck starts elsewhere, the same card produces different commands.
- **Not seen yet:** card's `SEARCH` state (turn in steps, head scan with `look`) until the bound object is found.
- **Task redirection** ("go to tag 2", "stop at 30 cm"): bindings are parameters of the card (`target_id`,
  `standoff_m`), filled by the LLM from the instruction once per task (1 call).
- **Card no longer fits** (new subgoal, different order, object type with no detector): Flash mode is out of scope →
  agent mode: the LLM plans per turn, using the card as a structural prior and global memory (paper's behaviour).
- **Practice must cover the test spread:** sim practice randomizes tag pose (position, ±30° yaw), duck start pose and
  heading, lighting, plus distractor tags; tolerances in `expect` are set from the spread across practice runs.
  Test layouts are generated from disjoint seeds (sim) and new taped positions (real).
- **Real grounding check before the demo:** compare ArUco range/bearing with a tape measure at 3 distances.

## 4. Few LLM calls
- Card runner is deterministic: **0 LLM calls on the nominal path**. LLM is called only when a guard fails (§5).
- When called, the LLM gets a fixed short prefix (catalog + card + memory, cache-friendly) plus card state, last 3
  results and one image; it returns one primitive or `resume <state>`.
- Count calls/tokens per episode (benchmark metric).

## 5. When to step in (escalation ladder)
1. `expect` fails → card's own `on_fail` branch (e.g. lost tag → `SEARCH`), at most 2 times per state.
2. Still failing, or an unknown situation (tag seen but range grows, tilt > 20°, no progress in 10 s) → **LLM takes
   over** one primitive per turn, with card context, until it can `resume` a card state.
3. Fall, safety fault, or LLM fails twice → **human** (stop, stage, restart); logged as an intervention.
- Every LLM takeover that ends in success is saved as a **card patch candidate** (new branch/threshold).

## 6. Data for memory and benchmark (one JSONL per episode)
- Per turn: `t, episode_id, mode(sim|real), card_id@version, state, decider(card|llm|human), primitive+args, result,
  observation summary, tokens`. Per episode: `outcome, time_s, final_range/lateral/heading error, llm_calls, tokens,
  interventions, falls, policy_id, notes`. Real runs also keep the executor 50 Hz CSV (targets, positions, IMU, voltage).
- **Global memory** (`memory/global.md`): rules distilled from failures (e.g. "tag undetectable < 0.15 m → trust ToF");
  a rule is promoted when its failure appears ≥ 2× and a later run succeeds with it. **Per-model memory**
  (`memory/<policy_id>.yaml`): `k_walk`, `k_turn`, drift/s, fall rate.
- **Benchmark protocol:** sim: 50 fixed seeds × {LLM-only, card+LLM fallback, card-only}; real: 5 trials from taped
  start marks, card+fallback. Metrics: success %, time to goal, LLM calls & tokens, falls, interventions, final error.
  `bench_report.py` turns the JSONL into the presentation table/plot; the console shows live counters in the demo.

## Division of work
- **Codex:** primitives API shim for sim (`sim_backend.py`), `practice.py`, JSONL logger, card runner + escalation,
  `compile_card.py`, `bench_report.py`; unit tests.
- **Claude:** card schema + first hand-written card from TASK_DESK_ARUCO.md, review every diff, act as planner in
  practice runs, set `k_walk`/`k_turn` from real logs.
- **Kevin:** real trials (battery held, start marks), video for the presentation.

## Order (demo today)
1. JSONL logger + real client + hand-written card (runs on real without sim practice) → real benchmark of 5 trials.
2. Escalation to Claude on card failure, logged.
3. Practice mode + `compile_card.py` + sim benchmark (after the demo if time runs out).

## Verification
- Unit tests: card runner on recorded observations reaches DONE; guard failure escalates exactly per ladder.
- Sim: 50-seed run produces JSONL; `bench_report.py` prints the three-condition table.
- Real: one full card run on the duck with log + video; benchmark table lists real trials with LLM-call counts.
