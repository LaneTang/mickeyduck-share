# MickeyDuck software architecture

Status: **owner's design, 2026-12-10. This file is the single source of truth.**
Replaces the Dec 6 draft (git history: `7ddaa8d`). The v1 console-to-controller path has run on the Pi with simulated motors. The physical walk is pending. See the [Dec 10 verification log](../agent-logs/2026-12-10_tlane-mac.md).
**(open)** = team decision still needed. **(proposed)** = Claude's suggestion, not yet confirmed by the owner.

## 1. Goal

- First milestone: the duck **really walks** from A to B (demo Dec 11).
- Then: a task in plain language ("walk to the tag") is solved by an agentic planner that calls primitives.
- Reference: Harness VLA (`docs/Harness VLA- Steering Frozen VLAs into Reliable Manipulation Primitives via Memory-Guided Agents.pdf`).
  Our learned primitive is the **RL walking policy** instead of a VLA.

## 1b. This is a harness for the agent

Everything below the planner (primitives, executor, controller, sensors) is the **harness**: the runtime the agent works through.
Design choices favour **agent efficiency** first: fewer turns, fewer tokens, less waiting per turn.

- **Small, fixed tool surface.** The v1 catalog is the whole interface. Short names, few typed parameters, clear limits in the schema.
- **Compact, structured results.** Every primitive returns short JSON: status, what changed (yaw, distance estimate),
  and a robot-state summary. No raw sensor streams to the agent.
- **Images only when useful.** One small settled image (about 512 px JPEG) per turn, or on request; ToF as one number.
- **Fast turns.** The harness answers immediately on end, failure or cancel; the agent never polls.
- **Clear errors the agent can act on.** Rejected calls say why and what range is allowed (`rejected: speed 0.4 > max 0.2`).
- **Stable prompt prefix.** System prompt, catalog and memory stay fixed between turns so prompt caching works.
- **Safety never depends on the agent.** It sits in the local controller, so the agent doesn't spend turns guarding the robot.

## 2. The design in one picture

```
 Task input (from the user, plain language)
        │
        ▼
 Agentic planner ──── picks from ────► Primitive library (action primitives only)
        │  one primitive call per turn     • policy-based: RL walking policy
        ▼                                  • deterministic: IK / direct joint control
 Primitive executor  (runs the primitive, can be interrupted)
        │  desired joint positions
        ▼
 Local controller  (passes targets through + safety; owns the servo ports)
        │
        ▼
 Servo firmware  (each HD-1910's own position controller) → motors

 Sensor node (always running, keeps the latest state):
   IMU + joint states ──► primitive executor  (fast, 50 Hz)
   camera + ToF       ──► agentic planner     (for reasoning)
   primitive result + robot-state summary ──► agentic planner (from the executor)
```

## 3. Primitive library

There is **one kind of primitive: the action primitive.** It comes in two categories.

### Policy-based primitives

- Use **only our RL policy**: fine-tuned from Pollen Robotics' `velstand` policy (mouth-v1 layout, 65 inputs → 15 outputs).
- The primitive steers the policy through its **command inputs** (forward speed, sideways speed, turn rate; head and body commands).
- The policy outputs targets for all 15 joints, including head and mouth.
- **All leg motion goes through the policy.** The legs can't keep balance without it, so there are no deterministic leg moves.

### Deterministic primitives

- **IK and direct joint control** of head, mouth or a single joint.

### Catalog

**v1 = demo set (owner, Dec 10):** `stand`, `walk`, `turn`, `look`, `nod`, `home`, `joint`, `relax`.

| Primitive | Category | Parameters | Ends when | v1 |
|---|---|---|---|---|
| `stand()` | policy | none | settled (zero command) | yes |
| `walk(speed, duration)` | policy | m/s (± = forward/back), s | duration over, or cancelled | yes |
| `turn(angle)` | policy | rad (±); closed on IMU yaw | yaw error below tolerance, or timeout | yes |
| `look(yaw, pitch)` | deterministic | head angles within limits | head settled | yes |
| `nod(times)` | deterministic | count | gesture done | yes |
| `home()` | deterministic | none | slowly at the HOME stand pose | yes |
| `joint(name, angle)` | deterministic | joint name, rad | joint settled (debug) | yes |
| `relax()` | deterministic | none | torque off (safe shutdown) | yes |
| `sidestep(speed, duration)` | policy | m/s, s | duration over | later |
| `walk_arc(speed, turn_rate, duration)` | policy | m/s, rad/s, s | duration over | later |
| `look_while_walking(yaw, pitch)` | policy | head command | next primitive | later |
| `shake(times)`, `tilt(angle)` | deterministic | count / rad | gesture done | later |
| `mouth(open)`, `quack()` | deterministic | 0–1 / none | done | later |

- `stop` (cancel the running primitive) and `estop` are **executor commands**, not primitives.
- Deterministic primitives run only while the duck **stands** (no walking command), so they never fight the policy for the head.
  `look`/`nod` while walking would go through the policy's head command (`look_while_walking`, later).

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
- Runs the **50 Hz loop** for the active primitive:
  latest IMU + joint states (from the sensor node) → primitive → (policy-based: build the 65 inputs, run the ONNX policy)
  → publish **desired joint positions** to the local controller.
- **Policy runtime contract** (must match training exactly; reference: `microduck_rl/scripts/infer_policy.py`):
  - joint order: left leg 5, neck/head 4, mouth, right leg 5
  - inputs: gyro 3, gravity 3, joint positions relative to HOME 15, joint velocities 15, previous action 15,
    velocity command 3, head command 4, body command 6, mouth command 1
  - target = HOME + **1.0** × action (action scale 1.0)
  - (proposed) "joint position relative to HOME" uses the **training** HOME (DEFAULT_POSE). Servo counts map to sim joint
    angles through `joints.yaml` (zero + sign per joint). The hand-posed stand pose saved on Dec 10 is a start pose,
    not this zero, and the leg zeros were never set for real: check them before the policy drives the legs.
  - servo gains and command delay as in training
- **Startup:** torque on, holding the current pose; blend into the policy over about 1 s; report `READY` when settled.
  (proposed) Not `READY` unless every sensor the loop needs is healthy (IMU fresh, all 15 joints answering)
  and, standing still, the IMU gravity reads about [0, 0, −1] (`level_check()`): catches a wrong IMU mount.
- **Command expiry:** if no command arrives for 200 ms, ramp to zero speed (the duck stands).

## 5b. Local controller

- Receives desired joint positions and sends them to the servos.
- **No extra PID on top.** The servo firmware already runs position control, and the policy was trained with targets
  going straight to that controller (with its gain). An extra loop would change what the policy learned.
  Torque control would need a policy trained for it.
- Applies safety (section 6) last, right before the servos.
- **The only program that opens the servo serial ports.** It also reads back joint positions, velocity, voltage and
  temperature and hands them to the sensor node.

## 6. Safety

Lives next to the motors, so it works even if the planner or network fails.

| Check | Condition | Action |
|---|---|---|
| Command expiry | no command for 200 ms | ramp to zero, stand |
| Fall | tilt > 45° for 3+ ticks | torque off / soft, result `fell` |
| E-stop | button (console or keyboard) | torque off at once |
| Joint limits | target outside the calibrated range | clamp and log |
| Low voltage | servo bus voltage below threshold | stop, stand, report |

## 7. Node design (ROS 2, owner's design)

The Pi runs ROS 2 Jazzy. The four v1 robot nodes share the `duck` container. The planner is planned. Agent Channel runs in its own container on the same Pi.

| Node | Does | Inputs | Outputs |
|---|---|---|---|
| `agentic_planner` | LLM, memory, one primitive call per turn | `/task`; `/camera/image/compressed`, `/tof/range`; `/robot_state` | goals to action `/primitive` (and cancel) |
| `primitive_executor` | primitive library + runs one primitive at a time; ONNX policy for policy-based ones | action `/primitive`; `/imu`, `/joint_states` | `/joint_targets` (desired positions, 50 Hz); `/robot_state`; action feedback + result |
| `local_controller` | passes targets to servo firmware, safety, owns the 3 servo ports | `/joint_targets`; `/estop` | servo writes; raw joint readings to the sensor node |
| `sensor_node` | always running; keeps the latest sensor state; **the only program that opens the IMU, ToF and camera** | IMU (BNO08X), joint readings, camera, ToF | `/imu`, `/joint_states` (50 Hz+); `/camera/image/compressed`, `/camera/camera_info`, `/tof/range`; sensor health |
| `console_bridge` | WebSocket bridge for the dashboard console (rosbridge) | all topics below | `/task`, `/estop`, `/primitive` goals (v1) |
| `agent_channel` | Shared action history for development agents | completed actions from Codex, Claude and teammates | ordered live events and cursor-based history |

### Agent Channel

After completing an action, each agent records its name, the action and the observed result. The Pi assigns a UTC timestamp and a sequence number, commits the entry to SQLite, then publishes it. A teammate can follow new entries or catch up after a disconnect using the last sequence it read. This development service runs independently of the robot launch and has no motor or sensor interfaces. The [Agent Channel guide](../software/mickeyduck_ws/src/duck_agent_channel/README.md) documents the SSH client and native ROS interfaces.

### Topics, actions and services

| Name | Type | From → to | Rate | Content |
|---|---|---|---|---|
| `/task` | `std_msgs/String` | console → planner | per task | task text from the user |
| `/console/challenge` | `std_msgs/String` | executor → console | 50 Hz | random token issued and timed on the Pi |
| `/console/heartbeat` | `std_msgs/String` | console → executor | per challenge | connection-scoped session ID and echoed token, joined by `/` |
| `/console/heartbeat_ack` | `std_msgs/String` | executor → console | per accepted echo | the console enables motion after its own echo is confirmed |
| `/primitive` | action `duck_interfaces/Primitive` | planner or console → executor | one per turn | goal: name + JSON args, console session and challenge for v1 · feedback: progress · result: status + JSON summary |
| `/robot_state` | `duck_interfaces/RobotState` | executor → planner, console | 10 Hz | mode, active primitive, yaw, tilt, fallen, battery voltage; (proposed) sensor health per sensor (ok / stale / down, rate) |
| `/imu` | `sensor_msgs/Imu` | sensor_node → executor | 50–100 Hz | gyro, orientation (gravity) |
| `/joint_states` | `sensor_msgs/JointState` | sensor_node → executor | 50 Hz | 15 positions (rad, relative to calibration zero), velocities |
| `/joint_targets` | `sensor_msgs/JointState` (position only) | executor → local_controller | 50 Hz | 15 desired positions (rad) |
| `/servo_raw` | `duck_interfaces/ServoRaw` | local_controller → sensor_node | 50 Hz | raw counts, voltage, temperature, errors |
| `/camera/image/compressed` | `sensor_msgs/CompressedImage` | sensor_node → planner, console | 5–15 Hz | JPEG, already turned upright (camera is mounted 180°) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | sensor_node → planner (tag detector) | with each image | (proposed) intrinsics for the upright image; tag distance needs them |
| `/tof/range` | `sensor_msgs/Range` | sensor_node → planner, console | 10–30 Hz | distance (m); no target = `+inf` (REP 117) |
| `/planner/log` | `std_msgs/String` | planner → console | per turn | the planner's one-line reason + call |
| `/estop` | service `std_srvs/Trigger` | console, keyboard → local_controller | on demand | torque off at once |

Notes:

- **ROS 2 actions are the primitive interface:** goal, feedback, result, and cancel (= interruption).
- **Timing:** the fast path sensor → executor → controller → servos must fit in 20 ms. Run `sensor_node`,
  `primitive_executor` and `local_controller` as **composable nodes in one process** so messages pass in memory.
  They stay separate nodes in code and in the diagram.
- `sensor_node` reads joint states through `local_controller`, because only one program may own each servo port.
- **Perception goes only to the planner.** The executor never needs camera or ToF.
- **Planner on the Pi** (proposed): it only needs internet for the LLM API and avoids ROS 2 traffic between machines.
- The servo dashboard must be stopped while `local_controller` runs.

### Sensor handling (proposed, from bench bring-up Dec 10)

Problems found on the bench, each fixed in software:

| Found on the bench | Fix | Where |
|---|---|---|
| Two programs on the BNO08x made it reset every few seconds (stale data, 85 % fresh). Alone: 100 % fresh, 0 resets in 30 s. | One owner per device: `sensor_node` alone opens the IMU, ToF and camera. The dashboard and tools read topics. Stop the bench dashboard (`~/servo_dash/stop.sh`) before launch. | `sensor_node`, launch |
| IMU adapter was for the BNO055. | Use `duck_core/adapters/bno08x` (bus 3, 0x4B, INT on GPIO25 = pin 22, `data_ready=GpioInt()`): background read thread (`read()` ~15 µs), stale after 50 ms, re-enables reports after a chip reset. Tested on hardware. | `duck_sensors` |
| IMU mount vs. body frame unknown. | Mount rotation in config; `level_check()` at startup (see section 5). | `config/imu.yaml` |
| Camera image is upside down (mounted 180°). | Turn the image 180° before publishing; for those images cx' = 639 − cx, cy' = 479 − cy, p1 and p2 change sign (fx, fy, k1–k3 unchanged). | `sensor_node` |
| Camera calibration exists only as a file. | Publish `/camera/camera_info` from `config/camera_aruco/camera_intrinsics.yaml` (Mickey17, owner OK Dec 10; recheck after the refocus is P2). | `config/camera.yaml` |
| Camera settings reset on replug (anti-flicker was 50 Hz). | Set V4L2 controls each time the camera opens: power line 60 Hz, 640×480 MJPG. | `sensor_node` |
| ToF stuck on its hidden register page after a program was killed mid-init (ID read 00 00 07 instead of EE AA 10). | Before every init write 0xFF = 0x00 and 0x80 = 0x00; re-init when the ID is wrong. | `sensor_node` ToF driver |
| ToF can run with 0 % valid readings (sensor window blocked). | `+inf` for no target; health `down` after a few seconds with no valid reading, so the planner ignores ToF. | `/tof/range`, health |
| No view of sensor health. | Per-sensor health (ok / stale / down, rate) in `/robot_state`; shown in the console. | `RobotState.msg` |
| Stacked copies of a restart loop kept a second program on the sensors. | Start everything from one launch file under one systemd service: one copy, restart on crash, start at boot. | `duck_bringup` |

### Dashboard console (owner's design, Dec 10)

The console is the human interface for the demo and the presentation.

- **A local website on the laptop**, connected to the Pi over **SSH** (tunnel to `console_bridge` on the Pi).
- Functions:
  - **Task box:** type the task in plain language → `/task` → planner.
  - **Console:** live camera with ToF distance, robot state, active primitive, the planner's reasoning per turn,
    the primitive results (call → result timeline).
  - **Manual primitive buttons** (v1 demo, replaces the keyboard client): stand, walk, turn, look, nod, home, joint, relax, stop.
  - **E-stop** button, always visible.
- Console heartbeat (owner, Dec 10): bind a motion goal to its issuing connection. The Pi expires its heartbeat 150 ms after issuing the most recent challenge that connection answered. The next 50 Hz executor tick reduces the velocity command toward zero, leaving scheduling margin within the 200 ms disconnect budget. Fresh replies from another tab or a reconnected console cannot resume interrupted motion. The local controller separately enforces target expiry if the executor stops publishing.
  Keep a physical way to cut servo power during the demo.
- Connection: `ssh -L 9090:localhost:9090 mickey@<pi>` then open the local site; it talks to rosbridge on `ws://localhost:9090`.
- The existing servo dashboard (`tools/servo_dash`) can be reused as the starting point for the UI.

### Directory layout (ROS 2 workspace on the Pi, `~/mickeyduck_ws`)

```
src/
├── duck_interfaces/        # Primitive.action, RobotState.msg, ServoRaw.msg
├── duck_sensors/           # sensor_node: BNO08X (duck_core/adapters/bno08x), camera (upright + camera_info), ToF, joint state, health
├── duck_control/           # local_controller: 3 Feetech buses, safety, e-stop
├── duck_executor/          # primitive_executor
│   ├── executor_node.py    # action server, one primitive at a time
│   ├── policy_runtime.py   # 65-input obs builder + ONNX, HOME + 1.0 × action
│   └── primitives/
│       ├── policy/         # stand.py  walk.py  turn.py
│       └── direct/         # look.py  nod.py  home.py  joint.py  relax.py
├── duck_planner/           # agentic_planner (later): prompts/, memory/, llm_client.py
├── duck_teleop/            # keyboard_client (backup for the console)
└── duck_bringup/
    ├── launch/             # demo.launch.py: 3 fast nodes in one container + console_bridge
    ├── config/             # joints.yaml (IDs, zeros, signs), limits.yaml, policy.yaml, imu.yaml (mount), camera.yaml (intrinsics, controls)
    └── systemd/            # (proposed) duck.service: one copy of demo.launch.py, restart on crash

models/                     # policy .onnx, never in git
logs/                       # episode traces, timing

console/  (on the laptop)   # local dashboard website: index.html + app.js (roslibjs)
```

The existing `~/mickeyduck/duck_core` (Feetech bus, IMU adapters: `bno08x/` is the one on the robot, `bno055/` kept for reference; ONNX, safety, calibration) is reused inside
`duck_control`, `duck_sensors` and `duck_executor`.

## 8. Hardware facts the software relies on (Dec 10)

- Pi 5 and batteries are **off the duck** (tethered bench). Servo boards + IMU (GY-BNO08X) on the power support.
- 15 Feetech HD-1910 on three Waveshare boards over USB, found by serial number:
  L = `5B79015390` (IDs 20–24), R = `5B79016651` (IDs 10–14), U = `5B8E115647` (IDs 30–34, mouth = 34).
- IMU: **GY-BNO08X, I²C `0x4B` on its own bus 3** (`i2c-gpio` overlay, pins 16 SDA / 18 SCL), INT on GPIO25 (pin 22). Wired and tested Dec 10.
  Datasheets: `datasheets/CEVA_BNO08X_*`, `CEVA_SH-2_*`. **Its mounting direction must match the model** (not measured yet).
- ToF: **VL53L0X**, I²C `0x29` on bus 1, one distance, up to ~2 m. Electrically OK; 0 % valid readings so far:
  the sensor window looks dirty or covered, cleaning pending (hardware).
- Camera: USB "USB2.0 CAM1", MJPG up to 1920×1080, used at 640×480. Lens focused Dec 10 (manual lens, no software focus).
  **Mounted upside down.** Intrinsics: Mickey17 file (`config/camera_aruco/camera_intrinsics.yaml`), fx 324.0, fy 321.9.
- Sim model: `model/mickeyduck`, offboard payload, 0.84 kg.

## 9. Demo build for Dec 11 (minimal)

- Nodes: `sensor_node`, `primitive_executor`, `local_controller` (one process).
- Primitives: the v1 set: `stand`, `walk`, `turn` (policy) and `look`, `nod`, `home`, `joint`, `relax` (deterministic).
- The dashboard console sends primitive goals (buttons) instead of the planner; stop = cancel, plus e-stop.
  Keyboard client as backup.
- Test order: duck in the air → feet on the ground, held → short walk with a hand ready.
- The planner and the camera/ToF parts of `sensor_node` add on later without a rewrite.

## 10. Open decisions

| # | Decision | Options | Needed by |
|---|---|---|---|
| D1 | Head control while walking | v1: deterministic primitives only while standing (in doc); later: head via policy head command | confirm |
| D2 | Primitive transport | ROS 2 actions (owner, Dec 10) | decided |
| D3 | Planner location | Pi (proposed) · laptop | before the planner |
| D4 | ToF stop reflex in safety | yes, as a safety check only · no, ToF stays planner-only | before walking near obstacles |
| D5 | Safe mode after a fall | torque off · soft hold | before the first real walk |
| D6 | LLM model | chosen by a latency test | before the planner |
| D7 | Tag type and size | AprilTag 36h11 or ArUco, size for the range | before perception tests |
