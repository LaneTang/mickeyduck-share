# MickeyDuck software architecture

Status: **owner's design, 2026-12-10. This file is the single source of truth.**
Replaces the Dec 6 draft (git history: `7ddaa8d`). Nothing here has run end to end yet.
**(open)** = team decision still needed. **(proposed)** = Claude's suggestion, not yet confirmed by the owner.

## 1. Goal

- First milestone: the duck **really walks** from A to B (demo Dec 11).
- Then: a task in plain language ("walk to the tag") is solved by an agentic planner that calls primitives.
- Reference: Harness VLA (`docs/Harness VLA- Steering Frozen VLAs into Reliable Manipulation Primitives via Memory-Guided Agents.pdf`).
  Our learned primitive is the **RL walking policy** instead of a VLA.

## 2. The design in one picture

```
 Task input (from the user, plain language)
        │
        ▼
 Agentic planner ──────────── picks from ───────────┐
        │  one primitive call per turn               │
        ▼                                            ▼
 Primitive executor  ◄──── runs ──────  Primitive library (action primitives only)
        │  orchestrates, can interrupt                 • policy-based: RL walking policy
        ▼                                              • deterministic: IK / direct joint control
 Desired joint positions
        │
        ▼
 Local microcontroller = servo firmware (each HD-1910 holds its own position)
        │
        ▼
 Motors

 Sensor feedback:
   IMU + joint states ──► primitive executor  (fast, 50 Hz)
   camera + ToF       ──► agentic planner     (for reasoning)
   primitive result + robot-state summary ──► agentic planner
```

## 3. Primitive library

There is **one kind of primitive: the action primitive.** It comes in two categories.

### Policy-based primitives

- Use **only our RL policy**: fine-tuned from Pollen Robotics' `velstand` policy (mouth-v1 layout, 65 inputs → 15 outputs).
- The primitive steers the policy through its **command inputs** (forward speed, sideways speed, turn rate; head and body commands).
- Examples (v1): `walk(speed, duration)`, `turn(angle)`, `sidestep(speed, duration)`, `stand()`.
- The policy outputs targets for all 15 joints, including head and mouth.

### Deterministic primitives

- **IK and direct joint control**: tilt the head, nod, move one motor.
- Examples (v1): `head_tilt(angle)`, `nod(times)`, `look(yaw, pitch)`, `mouth(open)`, `joint(name, angle)`.

### Rules for every primitive

- **Small and parameterized.** The planner sets speed, angle and duration. A primitive does not find its own target.
- **Ends with a result:** `success`, `timeout`, `cancelled`, `fell`, `rejected`, plus a short state summary.
- **Can be interrupted.** On cancel it ramps down and settles, then returns `cancelled`.

## 4. Agentic planner

Works like Harness VLA: **one primitive per turn, in a closed loop.**

```
read (task, camera image, ToF, last result, robot state, memory)
  → choose ONE primitive call (JSON: name + arguments)
  → executor runs it until it ends
  → observe the effect, recover if needed
  → repeat until the task is done or the step budget runs out
```

- **Perception lives here.** The planner locates the target from the camera (and ToF) and turns it into primitive arguments,
  for example `turn(25°)` then `walk(0.15 m/s, 2 s)`.
- **Drift is fixed between primitives**: after each short primitive, the planner looks again and corrects.
  Walking is stop-and-go by design (an LLM turn takes about 1–3 s).
- **Memory** (as in Harness VLA):
  - task memory: successful primitive sequences (JSONL), reused as few-shot examples
  - global memory: general rules and known failure modes
- **Validation:** the call is checked against the primitive schema and its limits. Invalid twice → ask the human.

## 5. Primitive executor

- Runs **one primitive at a time**. A new call while one runs is rejected unless it cancels the old one.
- Each primitive is a small state machine: `START → RUNNING → RAMP_DOWN → SETTLING → DONE(result)`.
- Runs the **50 Hz control loop** on the Pi:
  read servos + IMU → active primitive → (policy-based: build the 65 inputs, run the ONNX policy) → safety → write joint targets.
- **Policy runtime contract** (must match training exactly; reference: `microduck_rl/scripts/infer_policy.py`):
  - joint order: left leg 5, neck/head 4, mouth, right leg 5
  - inputs: gyro 3, gravity 3, joint positions relative to HOME 15, joint velocities 15, previous action 15,
    velocity command 3, head command 4, body command 6, mouth command 1
  - target = HOME + **1.0** × action (action scale 1.0)
  - servo gains and command delay as in training
- **Startup:** torque on, holding the current pose; blend into the policy over about 1 s; report `READY` when settled.
- **Command expiry:** if no command arrives for 200 ms, ramp to zero speed (the duck stands).

## 6. Safety

Lives next to the motors, so it works even if the planner or network fails.

| Check | Condition | Action |
|---|---|---|
| Command expiry | no command for 200 ms | ramp to zero, stand |
| Fall | tilt > 45° for 3+ ticks | torque off / soft, result `fell` |
| E-stop | button (console or keyboard) | torque off at once |
| Joint limits | target outside the calibrated range | clamp and log |
| Low voltage | servo bus voltage below threshold | stop, stand, report |

## 7. Node design (ROS 2, proposed)

The Pi already runs ROS 2 Jazzy in the `duck` container.

| Node | Runs on | Does | Talks over |
|---|---|---|---|
| `duck_control` | Pi | primitive executor + library, policy runtime, safety, servo buses, IMU. **One process, fixed 50 Hz.** | action server `/primitive` (goal, feedback, result, cancel); publishes `/robot_state`; service `/estop` |
| `perception` | Pi | camera and ToF drivers | publishes `/camera/image/compressed`, `/tof/range` |
| `agentic_planner` | Pi (proposed) | LLM client, memory, planning loop | action client of `/primitive`; subscribes `/camera/...`, `/tof/range`, `/robot_state` |
| `console` | browser | live view, planner reasoning, e-stop | reads topics through the Pi web dashboard |

Why this cut:

- **The 50 Hz loop stays in one process.** IMU → policy → servos must happen every 20 ms. Splitting it over nodes adds delay and jitter.
  The existing `duck_core` loop on the Pi becomes the core of `duck_control`.
- **ROS 2 actions are the primitive interface.** They give cancel (= interruption), feedback while running, and a result.
- **Perception goes only to the planner**, as the design says. `duck_control` never needs camera or ToF.
- **Planner on the Pi** (proposed): it only needs internet for the LLM API, and it avoids ROS 2 traffic between machines
  (DDS discovery over Tailscale is unreliable). The laptop only opens the console in a browser.
- Only `duck_control` opens the servo serial ports. The servo dashboard must be stopped while it runs.

## 8. Hardware facts the software relies on (Dec 10)

- Pi 5 and batteries are **off the duck** (tethered bench). Servo boards + BNO055 on the power support.
- 15 Feetech HD-1910 on three Waveshare boards over USB, found by serial number:
  L = `5B79015390` (IDs 20–24), R = `5B79016651` (IDs 10–14), U = `5B8E115647` (IDs 30–34, mouth = 34).
- IMU: BNO055, I²C `0x28` (not wired yet). **Its mounting direction must match the model.**
- ToF: **VL53L0X**, I²C `0x29`, one distance, up to ~2 m.
- Camera: USB "USB2.0 CAM1", MJPG up to 1920×1080, used at 640×480. Lens focus to fix.
- Sim model: `model/mickeyduck`, offboard payload, 0.84 kg.

## 9. Demo build for Dec 11 (minimal)

- `duck_control` only, with `walk`, `turn`, `stand` (policy-based) and `head_tilt`, `nod` (deterministic).
- A keyboard client instead of the planner: forward, turn, stop, e-stop.
- Test order: duck in the air → feet on the ground, held → short walk with a hand ready.
- The rest of this design stays the same, so the planner and perception nodes add on later without a rewrite.

## 10. Open decisions

| # | Decision | Options | Needed by |
|---|---|---|---|
| D1 | Head control while walking | policy owns the head while walking (head moves via its head command) · deterministic primitives only when standing · split joints | before deterministic primitives run with the policy |
| D2 | Primitive transport | ROS 2 actions (proposed) · other | before the planner |
| D3 | Planner location | Pi (proposed) · laptop | before the planner |
| D4 | ToF stop reflex in safety | yes, as a safety check only · no, ToF stays planner-only | before walking near obstacles |
| D5 | Safe mode after a fall | torque off · soft hold | before the first real walk |
| D6 | LLM model | chosen by a latency test | before the planner |
| D7 | Tag type and size | AprilTag 36h11 or ArUco, size for the range | before perception tests |
