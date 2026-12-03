# Pretrained MicroDuck policy inputs and Feetech adaptation

Planning alignment (2026-12-01): the [walking demo roadmap](../ROADMAP.md) places the default-policy check on Dec 5, followed by fine-tuning, Kevin's simulation rollout, harness integration, whole-system simulation, and hardware rollout. This audit supplies the existing artifact/interface evidence; closed-loop results determine the required fine-tuning work.

Checked 2026-11-29. This is a source and desktop inference audit; no Pi, servo, or closed-loop simulation was operated.

## Check 1: Pretrained policy inputs

**Confirmed:** the released `alpha_walking.onnx` and `velstand.onnx` accept forward velocity, lateral velocity, and yaw rate through observation indices 48, 49, and 50. These are physical command values, not text prompts. `duration` is an execution-wrapper concern.

Pinned sources:

- [Training repository](https://github.com/pollen-robotics/microduck_rl/tree/0daab160d3fb1c2cbaba16a4a19052f36709dd9e).
- [Runtime observation builder](https://github.com/pollen-robotics/microduck/blob/4024f6ee4373d38ac0a60a79157bcfb57642be9c/duck-control/src/obs.rs).
- [Released model manifest](https://huggingface.co/pollen-robotics/microduck-policies/blob/236d1835b03ac7b45d962efbf2fe3a6940206112/manifest.json).

### Exact tensor contract

Both inspected artifacts have one float32 input `obs` of shape `[1,61]` and one output `actions` of shape `[1,14]`.

| Observation slice, zero-based | Contents | Runtime convention |
|---|---|---|
| `[0:3]` | Body angular velocity | Trunk frame, rad/s |
| `[3:6]` | Projected gravity | Trunk-frame unit vector; upright `[0,0,-1]` |
| `[6:20]` | Joint position relative to home | 14 joints, radians |
| `[20:34]` | Joint velocity | Same 14-joint order, rad/s |
| `[34:48]` | Previous raw policy action | Before output scaling and hardware conversion |
| `[48:51]` | `vx`, `vy`, `yaw_rate` | Forward and left in m/s; rotation about body z in rad/s |
| `[51:55]` | Head/neck commands | Home-relative neck pitch, head pitch, head yaw, head roll |
| `[55:61]` | Body pose commands | x, y, z, roll, pitch, yaw; runtime keeps x, y, yaw zero |

Camera, ToF, ball coordinates, and measured base linear velocity are not inputs to this actor contract. Perception and orchestration can produce commands above it. Do not add extra sensor dimensions to an existing checkpoint.

The current upstream velocity environment config samples x velocity in `[-0.4,0.4]`, y in `[-0.3,0.3]` m/s, and yaw rate in `[-1,1]` rad/s. These are **current training configuration ranges**, not a demonstrated tracking envelope for these historical checkpoints or our hardware. Use measured limits per selected checkpoint.

### Joint and bus mapping

| Policy slots | Names | Intended physical IDs | MickeyDuck bus |
|---|---|---|---|
| 0–4 | Left hip yaw, hip roll, hip pitch, knee, ankle | 20–24 | Waveshare B |
| 5–8 | Neck pitch, head pitch, head yaw, head roll | 30–33 | Waveshare C |
| 9–13 | Right hip yaw, hip roll, hip pitch, knee, ankle | 10–14 | Waveshare A |
| Excluded | Mouth | 34 | Waveshare C |

The model metadata verifies the named joint order. ID mapping follows the upstream/replica convention and our diagram, but signs, mechanical zeros, and installed joint identity still require physical calibration. Never sort by ID to build a policy tensor.

Outputs are home-relative joint-position actions. The runtime forms targets as `home + selected_action_scale * action`, then applies configured filtering/constraints. Both inspected artifacts declare metadata `action_scale=1.0`; the runtime separately has per-mode scaling (e.g. a default walking scale of 0.9). Freeze and validate the model plus its deployment configuration together. Metadata stiffness/damping values are not Feetech register gains.

### Actual artifact checks

Downloaded from pinned Hugging Face revision `236d1835b03ac7b45d962efbf2fe3a6940206112`:

| File | Bytes | SHA-256 |
|---|---:|---|
| `alpha_walking.onnx` | 793705 | `e36332d383997d51401897734cd3e79cf5038406feddb18b4d57ecfb141daa6c` |
| `velstand.onnx` | 793705 | `ce894d30b3343036d499bfac1102bdaa58d59a21c1b58401ecb70fb6a2f63e0a` |

Both passed ONNX structural checking and loaded in CPU ONNX Runtime. On a synthetic upright/home-relative input with zero previous action and zero commands, outputs were finite. Perturbing only one command at a time produced these maximum absolute action differences from that synthetic baseline:

| Perturbation | alpha_walking | velstand |
|---|---:|---:|
| `obs[48] = 0.1` | 0.0730795 | 0.0485589 |
| `obs[49] = 0.1` | 0.0407865 | 0.0176990 |
| `obs[50] = 0.3` | 0.0751965 | 0.0488221 |

This establishes command sensitivity, not actual velocity tracking, balance, or sim-to-real transfer. No timing claim for the Pi follows from this desktop test.

The pinned manifest identifies XL330 hardware and 50 Hz. It describes `velstand` as the default walking slot with standing at zero command; the older `alpha_walking` remains useful as a comparison baseline. Same input shape does not imply identical command semantics across skills: sitstand encodes posture in the twist-x slot, and other skills may encode phase there. The primitive executor must select the network and its command encoding together.

### Consequence for look()

Four head/neck joints are policy-controlled. While walking, route `look()` through the head command block, mapping requested viewing angles to the four supported joint deltas. Do not run an independent position writer against the same joints or double-add head offsets. Direct position control can be a separate, explicitly arbitrated mode when the locomotion policy does not own those joints.

## Check 2: Feetech adaptation

### Software interface and calibration

1. Implement/adapt an HD-1910 protocol backend; do not use the XL330 protocol or register initialization. Confirm firmware, expected position/PD operating mode, byte order, speed units, and feedback interpretation on delivered servos. The public historical Feetech backend is a reference, not our completed port: [source](https://github.com/fanhao375/microduck/blob/8db8f00c8fc5278d0bdf43f96934531c37ee2780/duck-control/src/bus_feetech.rs).
2. Measure zero, direction, and travel for each joint. Convert raw positions into model radians and invert the conversion for targets. Do not transfer XL330 EEPROM offsets or example replica zero tables as physical calibration.
3. Provide one coherent state across three buses; use stable port identities, per-sample timestamps, bounded waits, and stale-state handling. The official runtime inspected here assumes a single motor bus. Measure full read–infer–write timing against the 20 ms/50 Hz contract on the Pi.
4. Implement a BNO055 I²C adapter producing trunk-frame gyro in rad/s and projected gravity as a unit vector. Validate mounting, signs, latency, and stale-data behavior; the upstream bus-IMU decoder is not a BNO055 driver. BNO085 evidence is not BNO055 validation.
5. Preserve observation assembly, home pose, action interpretation, normalization in the export, and previous raw action. Validate numeric parity with upstream on recorded observations before moving hardware.

### Actuator dynamics and simulation

Communication compatibility alone cannot establish gait compatibility. Identify or measure P/D response, torque/current limiting, position profiling, friction/backlash, voltage sag, and delay. Gain register numbers do not carry the same physical meaning across servo families.

An existing [HD1910 training baseline](https://github.com/fanhao375/microduck-replica/blob/d36e223e6a6e5ad5a89d4b1ec2a50f0c1f4da601/software/training/docs/hd1910-baseline.md) provides MicroDuck geometry with a Feetech BAM actuator model. Its [factory](https://github.com/fanhao375/microduck-replica/blob/d36e223e6a6e5ad5a89d4b1ec2a50f0c1f4da601/software/training/src/mjlab_microduck/tasks/microduck_hd1910_env_cfg.py) uses the public LuwuDynamics 1910 M6 parameters with training `kp_fw=5`, supply randomization 7.4–8.0 V, and 3–6 simulation-step command delay (documented 15–30 ms). These are reference model settings, not approved hardware register values.

The baseline documentation reports short training/export checks, and explicitly says its short-run checkpoint has not learned walking. It retains original MicroDuck geometry/mass/inertia; it does not establish matching dynamics for our build. The older publicly accessible `feetech` runtime branch is documented as historical. Later replica runtime provenance points to a separate fork that returned “Repository not found” during this audit, so that later runtime was not source-audited here.

Our current drawing places the Pi, boards, and batteries on a bench rack. Model the actual moving mass and cable effects; do not silently assume an onboard battery or the stock mass distribution.

### Recommended sequence

1. Pin `alpha_walking` and `velstand` with their manifests and runtime settings.
2. Establish baseline tracking/fall results in the original simulation, then under the Feetech model with frozen weights (proposal policy A).
3. Calibrate real servos and compare modest bench responses with the model once hardware arrives.
4. Adjust the plant/controller model using measured evidence; quantify remaining tracking and stability gaps.
5. Fine-tune or train PPO policy B if required, retaining the same primitive API. Training is not needed merely to introduce vx/vy/yaw-rate conditioning.
6. Validate standing, transitions, limited walking, and turn-angle completion progressively. `turn(angle)` should close heading feedback around yaw-rate commands rather than assume a constant achieved rate.

A definitive choice of gait and gains awaits closed-loop simulation and hardware measurements. This audit confirms the input interface and reusable components, not locomotion readiness.
