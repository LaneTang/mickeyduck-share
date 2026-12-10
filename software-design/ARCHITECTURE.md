# MickeyDuck software architecture

Status: design draft, 2026-12-06. Nothing here has been run on hardware or in full-system simulation yet. Items marked **(unverified)** or **(open)** need a check or a team decision.

## 1. Purpose and scope

The first presentable milestone is a **live walk-to-tag demo**:

- A fiducial tag marks the destination. It can be placed anywhere and moved during the demo.
- The duck starts wherever it is standing. There is no start tag and no map.
- The duck starts standing, but its joint angles are not assumed to be exactly at the default (HOME) pose.
- An agentic LLM planner reaches the tag by calling primitives, the same way HarnessVLA steers a frozen VLA.

The structure follows HarnessVLA ("Steering Frozen VLAs into Reliable Manipulation Primitives via Memory-Guided Agents", `docs/`). It has the same parts: a primitive library, an agentic planner and memory (task memory plus global memory). The difference is that the VLA primitive is replaced by an **RL locomotion primitive**: the pretrained or fine-tuned MicroDuck `velstand` policy.

Out of scope for this milestone: kicking, soccer, ground pick, sitting, the mouth, policy switching, automatic recovery from a fall, and global localization or mapping.

## 2. Design principles

1. **The policy never stops.** `velstand` runs at 50 Hz from startup to shutdown. At a zero command it stands and balances. A primitive starts and ends; the policy does not.
2. **The LLM is never in a control loop.** The planner chooses the next primitive while the duck stands still. All loops that need to react quickly (balance, heading, tag following, ToF stop, fall detection) run on the Pi.
3. **Every primitive can be stopped and always ends the same way.** Ramp the command down, wait until the robot settles, then return a structured result.
4. **Coordinates are relative to the robot.** Targets are measured from the duck's current pose. Odometry and IMU yaw only bridge short gaps when the tag is out of view.
5. **One API for simulation and hardware.** The planner, memory and primitives run unchanged against the MuJoCo backend or the real robot.
6. **Safety does not depend on upper layers.** Command expiry, ToF stop, fall detection and e-stop work even if the planner, network or executor fails.

## 3. Layer overview

```
 ┌───────────────────────────── Laptop / cloud ───────────────────────────────┐
 │ L4  Agentic Planner      multimodal LLM, one primitive call per turn        │
 │ L3  Memory               task memory (traces) + global memory (lessons)     │
 │ UI  Operator Console     camera + tag overlay, planner reasoning, e-stop    │
 └───────────────────────────────────┬────────────────────────────────────────┘
                                      │ Primitive API: call / feedback / result / cancel
 ┌──────────────────────────────── Raspberry Pi 5 ────────────────────────────┐
 │ L2  Primitive Executor   SCAN LOOK TURN WALK SIDESTEP WALK_TO_TAG ...       │
 │ P   Perception Service   tag detector, ToF summary, IMU yaw, odometry       │
 │ L1.5 Safety Supervisor   command expiry, ToF reflex, fall detect, e-stop    │
 │ L1  Policy Runtime       obs builder → velstand.onnx → joint targets @50 Hz │
 │ L0  HAL                  servo buses A/B/C, BNO055, ToF, camera, gamepad    │
 └────────────────────────────────────────────────────────────────────────────┘
          L0 has two backends: RealBackend (hardware) and SimBackend (MuJoCo)
```

Rates: L0/L1/L1.5 at 50 Hz · Perception at camera rate (~15–30 Hz, (unverified)) · L2 tick at 50 Hz · L4 about 0.1–0.5 Hz (one call per primitive).

### HarnessVLA to MickeyDuck mapping

| HarnessVLA | MickeyDuck |
|---|---|
| `VLA_ACT(prompt)`: frozen VLA steered by language | `WALK(...)`, `SIDESTEP(...)`: frozen RL policy steered by its command vector (vx, vy, yaw_rate, head) |
| `MOVE_TO(x,y,z)`: analytic IK | `WALK_TO_TAG(stop_dist)`, `TURN(θ)`: analytic controllers that send commands to the RL policy |
| `SET_GRIPPER` | none in v1 |
| RGB + depth observation | Head camera + ToF depth grid + tag detections |
| Robot state (eef pose, gripper) | IMU yaw, gravity vector, odometry since start, fallen flag, last primitive result |
| Task memory and global memory | Same. Filled in simulation first, then on hardware |

Important difference: in HarnessVLA, analytic primitives sit **beside** the VLA and skip it. In MickeyDuck they sit **on top of** the RL policy, because balance always needs the policy.

## 4. Layer specifications

### L0: Hardware abstraction layer (HAL)

One interface, `RobotBackend`:

```python
class RobotBackend(Protocol):
    def read_state(self) -> RawState: ...         # joints pos/vel, IMU gyro+gravity+yaw, ToF grid, timestamp
    def write_joint_targets(self, q: np.ndarray): ...  # 14 policy joints, radians, home-relative already resolved
    def set_torque(self, on: bool, hold_current: bool = True): ...
    def latest_frame(self) -> Frame | None: ...   # camera image + timestamp
```

**RealBackend**

- **Servos:** three Waveshare boards (A = right leg, B = left leg, C = head/neck) over USB. Map each to a persistent device ID, never to USB enumeration order.
- **Servo model:** 15 Feetech HD-1910. The policy uses 14 joints, named by policy slot, never sorted by servo ID (see `docs/research/PRETRAINED_POLICY_AND_FEETECH.md`). The mouth (ID 34) is held fixed in v1.
- **IMU:** BNO055 on GPIO I²C. Gives gyro, gravity vector and fused yaw.
- **ToF:** sensor labelled "L8CX" on the same I²C bus, `0x29` (unverified). If it is a VL53L8CX, it gives an 8×8 distance grid.
- **Camera:** USB camera, UVC, 640×480 (unverified model and frame rate).
- **Gamepad:** Bluetooth (unverified). Used only for e-stop and manual teleop.

**SimBackend**

- MuJoCo, using the microduck_rl MJCF and actuator model. The MickeyDuck URDF export can be used where the geometry differs.
- A simulated camera at the head-camera pose, with a tag texture placed in the scene.
- A simulated ToF made from ray casts in an 8×8 pattern.

### L1: Policy runtime

- **Fixed 50 Hz loop.** Each tick: read state → build observation → run ONNX → targets = HOME + action_scale · action → filter and limit → write.
- **Policy contract (open, see §9):**
  - legacy `velstand`: 61 inputs → 14 outputs
  - current mouth-v1: 65 inputs → 15 outputs
- **The runtime is matched to its model.** It loads the observation layout, action scale and joint order from the model's metadata or manifest, and keeps the ONNX file and its deployment config together as one versioned pair.
- **Command register:**
  - The only input from upper layers: `vx, vy, yaw_rate`, head command (4 values) and body command (roll/pitch).
  - Each write carries an **expiry** (default 200 ms). Once expired, the runtime ramps every command back to zero.
  - The ramp is limited, for example 0.5 m/s² for velocity, so a single write can never produce a step change.
- **Startup blend.** The starting pose is "standing", not exactly HOME:
  1. Turn torque on, holding the joints where they are.
  2. Initialize the previous-action input to zero, as in training.
  3. For about 1 s, send `q_target = (1-α)·q_measured_at_start + α·q_policy`, with α going from 0 to 1.
  4. After that, the policy has full control.
  5. Report `READY` once the settle check passes (see L2).
- **Timing:** record time per tick and missed deadlines. The ONNX model is small, but tick time on the Pi has not been measured yet (unverified).

### L1.5: Safety supervisor

Runs in the same process as L1, after the policy and before the HAL write.

| Check | Condition | Action |
|---|---|---|
| Command expiry | no command written for 200 ms | ramp to zero (the duck stands) |
| ToF reflex | forward ToF distance < `TOF_STOP` (e.g. 0.12 m) while vx > 0 | ramp vx to zero, set `blocked` |
| Fall | gravity-vector tilt > `FALL_TILT` (e.g. 45°) for 3 or more ticks | stop sending commands, switch to safe mode, set `fell` |
| E-stop | gamepad button, or console button | safe mode right away |
| Joint limits | target outside calibrated limits | clamp and log |

**Safe mode for v1:** soft torque (low stiffness) or torque off, decided during bring-up. **(open)** A person picks the duck up. Automatic stand-up is out of scope.

### Perception service (on the Pi)

- **Tag detector:**
  - AprilTag family 36h11. One known ID marks the destination.
  - From each frame: distance, bearing (horizontal angle to the tag) and the tag's facing angle, via solvePnP with calibrated intrinsics.
  - The detection is converted to the body frame using the head joint angles (camera-to-body extrinsics).
- **Tag tracker:**
  - Keeps the last sighting.
  - While the tag is out of view, it moves that estimate forward using odometry and IMU yaw.
  - Its confidence decays with time since the last sighting.
- **ToF summary:**
  - minimum distance in the forward cone, plus left, center and right minimums
  - an "obstacle present" flag
- **Odometry:**
  - **Heading** comes from IMU yaw.
  - **Translation** comes from integrating the commanded velocity, multiplied by a per-floor calibration factor (stored in global memory).
  - Both reset to zero at demo start.
- **Image capture for the planner:** JPEG at about 512 px wide, taken after the robot has settled.

### L2: Primitive executor

Every primitive is a state machine that the executor ticks at 50 Hz:

```
 START → RAMP_UP → RUNNING → RAMP_DOWN → SETTLING → DONE(result)
                      │           ▲
                      └── abort ──┘  (goal reached, timeout, ToF blocked, tag lost, cancel)
   any state ── fell ──► FAILED(fell)  (supervisor has already entered safe mode)
```

- **RAMP_UP / RAMP_DOWN:** change the command gradually over 0.3–0.5 s.
- **SETTLING:** "still" means gyro magnitude < ε_ω, joint velocities < ε_q and tilt < ε_tilt, all for N ticks in a row. If that doesn't happen within `SETTLE_TIMEOUT`, return `unstable`. Set these thresholds from simulation measurements of `velstand` coming to rest at zero command.
- **One primitive at a time.** A new call while one is running is rejected unless it comes with a cancel.
- **Cancelling:** always goes through RAMP_DOWN and SETTLING, never an immediate stop.

#### Primitive catalog (v1)

| Primitive | Type | Parameters | Ends when | Result fields |
|---|---|---|---|---|
| `SCAN()` | perception | — | head sweep finished (for example yaw −60°, 0°, +60°) | images[], tag detections per view |
| `LOOK(yaw, pitch)` | perception | head angles, within calibrated limits | head settled | image, tag detection |
| `TURN(theta)` | analytic (IMU yaw loop over yaw_rate) | angle in rad, ± | yaw error < tolerance, or timeout | status, final yaw |
| `WALK(distance, speed)` | RL + heading hold | m, m/s (clamped to the calibrated range) | estimated distance reached, timeout, ToF blocked | status, estimated distance moved |
| `SIDESTEP(distance, dir)` | RL (vy) | m, left/right | as for WALK | status, estimated distance moved |
| `WALK_TO_TAG(stop_dist)` | analytic (follows the tag, adjusts speed and heading) | m (default 0.30) | `success`: distance ≤ stop_dist · `lost`: tag not seen for > 1 s · `blocked` · `timeout` | status, final tag pose, path summary |
| `DONE(reason)` | ending | text | — | ends the episode |
| `ASK_HUMAN(question)` | ending | text | operator answers on the console | answer text |

`WALK_TO_TAG` keeps the head pointed toward the tag through the head command slots. It does not write head servo positions directly, because the policy controls those joints.

### L3: Memory

Stored as plain files that the planner can read, under `memory/` (in git):

- **Task memory** (`memory/traces/*.jsonl`): one file per successful episode. Each line is the observation summary, then the primitive call, then the result. The 1–3 most similar traces are added to the prompt as few-shot examples.
- **Global memory** (`memory/lessons.md`): short lessons in plain language, for example "on carpet, WALK distance estimate is 15% high," "after `lost`, SCAN before TURN." Lessons are written by a reflection step after each episode (an LLM call) and reviewed by a person before they are committed.
- **Calibration** (`memory/calibration.yaml`): numbers for each floor (speed scale, yaw drift). The executor reads them directly. It is not prompt text.

### L4: Agentic planner

**Loop:**

```
observe → prompt(system + memory + observation) → LLM → validate call → execute → result → repeat
```

It ends on `DONE`, on reaching the step or time limit, or on a `fell` result.

**Input each turn:**

- the task text
- the latest settled image(s)
- tag detections as numbers
- the ToF summary
- IMU yaw and odometry
- the last primitive and its result
- the step count
- memory

**Output:**

- exactly one primitive call, as a tool or function call matching the catalog schema
- a one-line reason, shown on the console

**Validation:**

- The schema is checked and parameters are clamped to calibrated limits.
- An invalid call goes back to the model once with the error.
- If it fails a second time, the planner calls `ASK_HUMAN`.

**Model requirements:**

1. multimodal: accepts images through the API
2. supports tool calling or structured JSON output
3. **fast:** median under about 3 s to a full answer with one 512 px image, measured from the demo network
4. reasoning effort set low or off

The model is chosen with the latency benchmark (see the checklist). **(open)** The design also supports an optional second tier: a stronger model only after `lost`, `blocked`, `unstable` or an invalid call.

**Latency budget:**

- planner calls run only while the duck stands still
- expected 3–6 calls per run
- prompt caching for the system prompt and memory
- 512 px JPEG
- short output

### Operator console (laptop)

The console shows:

- the live camera view with the tag overlay
- the current primitive and its state
- the planner's reason for each call
- ToF bars
- latency per call
- an e-stop button

It also handles `ASK_HUMAN` answers and the episode start/stop button.

## 5. Data contracts

```jsonc
// PrimitiveCall (planner → executor)
{ "id": "ep12-s04", "name": "WALK_TO_TAG", "args": { "stop_dist": 0.30 }, "reason": "tag visible at 1.8 m, path clear" }

// PrimitiveResult (executor → planner, memory)
{ "id": "ep12-s04", "status": "success",       // success | lost | blocked | timeout | unstable | fell | rejected | cancelled
  "duration_s": 7.9, "odom_delta": { "x": 1.42, "y": 0.11, "yaw": 0.08 },
  "tag": { "visible": true, "dist": 0.29, "bearing": 0.03, "facing": -0.21, "age_s": 0.0 },
  "tof": { "min_fwd": 0.41, "left": 0.9, "center": 0.41, "right": 1.2 },
  "image_ref": "ep12/s04.jpg" }

// Observation (executor → planner, after settle)
{ "t": 31.2, "yaw": 0.08, "odom": { "x": 1.42, "y": 0.11 }, "tilt_deg": 2.1,
  "tag": { ... }, "tof": { ... }, "images": ["ep12/s04.jpg"], "last_result": { ... } }
```

## 6. Deployment and processes

| Machine | Process | Contents | Notes |
|---|---|---|---|
| Pi 5 | `duck_rt` | L0 + L1 + L1.5 | One process with real-time priority and a fixed 50 Hz loop. Owns all hardware except the camera |
| Pi 5 | `duck_perception` | Camera, tag detector and tracker, ToF summary, odometry | Shares state with `duck_rt` through shared memory or local IPC |
| Pi 5 | `duck_executor` | L2, the Primitive API server | Writes only to the command register |
| Laptop | `harness` | L4 planner, L3 memory, LLM client | Sends calls over the Primitive API |
| Laptop | `console` | Operator UI | Reads planner events and the camera stream |

**Primitive API transport (open):** ROS 2 Actions (goal, feedback, result, cancel) or gRPC/WebSocket. ROS 2 matches the hardware baseline plan. gRPC is lighter on the Pi. Either works, as long as cancel and command expiry behave as described above.

**Network:** tethered bench setup first (see `docs/HARDWARE.md`). The laptop and the Pi are on one LAN, and only the planner needs the internet.

## 7. Episode flow (live demo)

1. The operator places the duck standing anywhere and places the tag anywhere.
2. `duck_rt` runs the startup blend → settle → `READY`. Odometry and yaw reset to zero.
3. The operator presses Start with a task such as "Walk to the tag."
4. Planner turn 1 sees the first observation. A typical sequence:
   - `SCAN` if the tag isn't visible
   - `TURN` toward it
   - `WALK_TO_TAG`
   - `SIDESTEP` or `WALK` around an obstacle when the result is `blocked`
   - `WALK_TO_TAG` again
   - `DONE`
5. If the tag moves while `WALK_TO_TAG` runs, the primitive follows it locally. If it goes out of view, the result is `lost`, and the planner decides what to do next.
6. The episode is logged. On success, the trace goes to task memory and the reflection step suggests lessons.

## 8. Failure handling

| Failure | Detected by | Handling |
|---|---|---|
| Planner or network stalls | command expiry | the duck stands. The console shows the stall, and the operator can retry or use teleop |
| LLM returns an invalid call | schema validation | one retry with the error, then `ASK_HUMAN` |
| Tag lost | `WALK_TO_TAG` returns `lost` | the planner calls SCAN, or turns toward the last known angle |
| Obstacle | ToF reflex, `blocked` | the planner calls SIDESTEP or BACK_UP, or detours |
| Fall | supervisor | safe mode, `fell`, the episode ends, a person resets |
| Policy unstable after stopping | SETTLING timeout | `unstable`. The planner waits or ends the episode, and the run is logged for analysis |
| Pi loop overrun | tick timing monitor | logged. Repeated overruns trigger safe mode |

## 9. Open decisions

| # | Decision | Options | Needed by |
|---|---|---|---|
| D1 | Policy family | legacy `velstand` 61→14 · mouth-v1 65→15 · fine-tuned for MickeyDuck servos and mass | before L1 on hardware |
| D2 | Primitive API transport | ROS 2 Actions · gRPC/WebSocket | before L2 |
| D3 | LLM model and tiers | decided by the latency benchmark | before L4 integration |
| D4 | Safe mode | torque off · soft hold | before the first hardware walk |
| D5 | Tag size and mounting | sized for the detection range needed | before perception tests |
| D6 | Camera model and intrinsics | confirm model, calibrate | before perception tests |

## 10. Suggested code layout

```
software/
  duck_rt/          L0 HAL (real + sim backends), L1 policy runtime, L1.5 supervisor
  duck_perception/  tag detector/tracker, ToF summary, odometry
  duck_executor/    L2 primitives + Primitive API server
  harness/          L4 planner, L3 memory, LLM client, prompts
  console/          operator UI
  memory/           traces/, lessons.md, calibration.yaml
  configs/          policy manifest + deployment config, joint map, limits, thresholds
  tools/            calibration scripts, latency benchmark, log viewer
```
