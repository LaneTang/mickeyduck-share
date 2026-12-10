# Handoff to Codex: build the v1 runtime (ROS 2 nodes + console)

Written 2026-12-10 (New York) on the Mac. Owner: the MickeyDuck project owner. Demo: **Dec 11, a real walk.**

## Read first

1. `CLAUDE.md` in this repo: the team rules (logging, sync, never push weights, ask before long jobs,
   show errors before fixing). They apply to you too.
2. **`software-design/ARCHITECTURE.md`: the single source of truth for the design.** The owner decided it.
   Don't change the design. If something can't work as written, stop and ask.
3. `tools/servo_dash/README.md`: the bench dashboard on the Pi (servo access, calibration, sensors).

## Goal

Implement the **v1** of the architecture on the Raspberry Pi:

- Nodes: `sensor_node`, `local_controller`, `primitive_executor` (one component container, 50 Hz), `console_bridge`.
- Primitives (v1, owner-chosen, no others):
  - policy: `stand`, `walk(speed, duration)`, `turn(angle)`
  - deterministic: `look(yaw, pitch)`, `nod(times)`, `home()`, `joint(name, angle)`, `relax()`
- Dashboard console: a local website on the laptop, connected over an SSH tunnel to rosbridge on the Pi.
  Primitive buttons, stop (cancel), e-stop, task box (publishes `/task`; no planner yet), live camera, ToF, robot state.
- Keyboard client as backup.
- **Not in v1:** the agentic planner, memory, any other primitive.

Topics, message types, rates and the directory layout are in ARCHITECTURE.md section 7. Use them as written.

## Access and facts

- Pi 5: `ssh mickey@100.71.225.97` (Tailscale). ROS 2 Jazzy runs in the `duck` docker container.
- Existing code to reuse: `~/mickeyduck/duck_core` on the Pi (Feetech bus, IMU and ONNX adapters, FastLoop,
  safety filter, calibration q = sign·(raw − zero)·2π/4096 with seam wrap, `joint_map.py`).
  Today its only entry point is `tools/bench_fast_loop.py` with a fake bus and a placeholder 54-input policy. Replace that with the real 65-input contract.
- Servos: 15 Feetech HD-1910, 3 Waveshare USB boards by serial number:
  L `5B79015390` (IDs 20–24), R `5B79016651` (10–14), U `5B8E115647` (30–34, mouth 34). Use `/dev/serial/by-id/*`.
- **IMU: GY-BNO08X at 0x4B on its own I²C bus 3** (pins 16/18, `i2c-gpio` overlay). Not the BNO055 the older notes mention.
  Two programs on one BNO08x make the chip reset.
- ToF: VL53L0X, I²C 0x29. Camera: first `/dev/v4l/by-id/*index0`, 640×480 MJPG.
- The docker container needs the serial ports, I²C bus 3 and the camera passed in. Check this first.
- Policy files: `~/mickeyduck/models/` on the Pi (Trial 1 `model_3399` ONNX now; a fine-tuned one may arrive later).
  **Never commit `.onnx` or `.pt`.**

## Policy contract (must match training exactly)

Reference: `microduck_rl/scripts/infer_policy.py` and the velocity env config (GPU laptop `tlane@tlane-ubuntu`, `~/Projects/MickeyDuck/microduck_rl`).

- Joint order: left leg 5, neck/head 4, mouth, right leg 5 (by joint name, not servo ID).
- 65 inputs: gyro 3, gravity 3, joint positions relative to HOME 15, joint velocities 15, previous action 15,
  velocity command 3, head command 4, body command 6, mouth command 1.
- Target = HOME (DEFAULT_POSE by joint name) + **1.0** × action. The old Pi runtime used 0.25: wrong.
- 50 Hz. Previous action starts at zero. Read `gait_period` etc. from the ONNX metadata if present.
- Servo stiffness in firmware must match the training actuator model. Check and report; don't guess.
- Gravity and gyro must be in the body frame the model uses. The IMU's mounting direction must be mapped. Report what you find.

## Rules for this job

- **The servo dashboard and your nodes can't run at once** (serial ports and the IMU). Stop it with `~/servo_dash/stop.sh`
  only when the owner says the robot is ready, and say so in the log. Never `pkill` it.
- Another agent session on the Mac is editing `tools/servo_dash/*` (uncommitted). Don't touch those files.
- **Safety first on hardware.** First runs with the duck in the air. Torque and walking only with the owner present.
  Never start a walk on the ground by yourself.
- Safety lives in `local_controller`: joint limits, rate limit, 200 ms command expiry → stand, tilt > 45° → torque off, e-stop.
- Test what you can without hardware: unit tests for the observation builder (compare against `infer_policy.py` on recorded inputs),
  a fake bus and fake IMU for the node graph, and a 50 Hz timing measurement on the Pi.
- Code lives in this repo under `software/mickeyduck_ws/` (sync to the Pi with git or rsync). Small commits, pushed.
- Log in `agent-logs/YYYY-MM-DD_<machine>.md` (New York time) and push after each log update.

## Suggested order (safest first)

1. `duck_interfaces` (Primitive.action, RobotState.msg, ServoRaw.msg) + `duck_bringup/config` (joints, zeros, signs, limits from the dashboard's `calibration.json`).
2. `local_controller` + `sensor_node`: read joints and IMU; `home` and `relax` with the duck in the air.
3. `primitive_executor` with the 5 deterministic primitives (in the air).
4. Policy runtime + `stand`, `walk`, `turn`. Check it in sim on the GPU laptop first if possible, then in the air, then on the ground with the owner.
5. Console website + `console_bridge` (rosbridge) + SSH tunnel. Keyboard client as backup.

## Done when

- `ros2 launch duck_bringup demo.launch.py` on the Pi starts all v1 nodes.
- From the console in the laptop browser: each v1 primitive runs, stop cancels, e-stop cuts torque.
- 50 Hz loop measured on the Pi, with missed-deadline count in the log.
- The owner has seen `stand` and a short `walk` on the ground.

## Open questions to ask the owner (don't decide alone)

- IMU mounting direction vs. the model frame.
- Servo firmware stiffness vs. the training actuator model.
- Which policy file for the demo (Trial 1 or the fine-tune, if it finishes).
