# MicroDuck locomotion training and MickeyDuck adaptation

Checked 2026-12-04. Upstream code inspected at `29fe1f1a50ba2f05f196c3979da8b42622413d21`; saved in `output/policy-adaptation/microduck_rl`. No GPU training, cloud job, policy upload, or hardware motion was started.

## Official training workflow

Pollen's [microduck_rl](https://github.com/pollen-robotics/microduck_rl) uses mjlab/MuJoCo Warp with PPO (rsl_rl), 50 Hz policy control, BAM servo dynamics, randomization and optional backlash. Training requires CUDA; CPU MuJoCo is available for policy rehearsal. The official robot definition is **MJCF**, exported from Onshape, with task-specific collision variants. A generic URDF import alone does not supply its actuator dynamics, observations, sensors, rewards or reset conventions.

The official default locomotion task is `Mjlab-Velocity-Flat-MicroDuck`; `Mjlab-VelStand-{Flat,Rough}-MicroDuck` also learns recovery. Example clean-environment smoke check, on a CUDA machine in that repository:

```sh
uv run train Mjlab-Velocity-Flat-MicroDuck \
  --env.scene.num-envs 64 --agent.max-iterations 5
```

Do the small check before any longer run. The official export path bakes observation normalization into ONNX. Do not export the actor alone and lose that normalization. See [README](https://github.com/pollen-robotics/microduck_rl/blob/29fe1f1a50ba2f05f196c3979da8b42622413d21/README.md) and [export implementation](https://github.com/pollen-robotics/microduck_rl/blob/29fe1f1a50ba2f05f196c3979da8b42622413d21/src/mjlab_microduck/export.py).

## What changed since our November policy audit

The source of truth is [layout.py](https://github.com/pollen-robotics/microduck_rl/blob/29fe1f1a50ba2f05f196c3979da8b42622413d21/src/mjlab_microduck/layout.py), not the stale 61-value statements still present in parts of the README.

| Family | Actor input | Actor output | Mouth | Joint order |
|---|---|---|---|---|
| Legacy policies previously audited | 61 | 14 | Separate runtime control | Left leg 5, neck/head 4, right leg 5 |
| Current `mouth-v1`, model API 3 | 65 | 15 | Policy action and explicit command input | Left leg 5, neck/head 4, mouth, right leg 5 |

Latest actor observation slices: gyro `[0:3]`, gravity `[3:6]`, joint positions relative to HOME `[6:21]`, velocities `[21:36]`, previous raw actions `[36:51]`, velocity commands `[51:54]`, head commands `[54:58]`, body commands `[58:64]`, mouth command `[64]`.

Current code includes `legacy_ckpt.py` and a load hook to expand old checkpoints while preserving old actor outputs: it remaps observations and joint actions and initializes the added mouth inputs/output and normalizer appropriately. This is an explicit migration, not permission to reshape a 61-value input or append an arbitrary actuator. Keep the deployed runtime and exported metadata consistent. The existing November audit remains valid for its pinned legacy ONNX files.

## Can we fine-tune released policies?

Yes. Pollen publishes **full training bundles** in [microduck-training](https://huggingface.co/pollen-robotics/microduck-training), including actor, critic, normalizers, optimizer and training counters. The deployment ONNX alone does not contain the complete state needed for ordinary PPO resumption. If only ONNX were available, actor reconstruction/distillation would be a separate project; it is unnecessary for the listed bundles.

Verified bundle metadata downloaded locally:

| Candidate | Bundle | Provenance and caveat |
|---|---|---|
| Exact old `alpha_walking.onnx` | `velocity2/441tzs6d_3750` | ONNX SHA matches our November audit exactly (`e36332d3…`). Bundle records bit-exact actor weights. Its historical code commit `2f1f76bc6…` is marked `on_remote: false`, so exact old source reproducibility is incomplete; use/test the current migration path rather than assuming that commit can be fetched. |
| Current production walking/recovery | `velstand/8l6w5drh_3998` | Trained December 2; source `fd0fa31471c17e0ee418f127e496598848fbd02a`, with `uncommitted.diff`. Includes expert/anchor bundle references and matches `pollen-robotics/velstand_prod/policy.onnx`. Restore the recorded source plus diff for exact reproduction. |

See saved `walking-bundle.json`, `velstand-production-bundle.json` and `training-bundles-index.md` under `output/policy-adaptation/`. Checkpoint metadata was checked; full `.pt` files were not loaded or benchmarked in this task.

The [official checkpoint workflow](https://github.com/pollen-robotics/microduck_rl/blob/29fe1f1a50ba2f05f196c3979da8b42622413d21/docs/training_checkpoints.md) distinguishes:

- **Resume:** same environment/training run; keep iteration and curriculum progress.
- **Warm start:** adapting to another task/robot; `MICRODUCK_WARM_START=1` resets iteration and environment step counters while retaining weights, normalizers and optimizer. It is not a reset of optimizer state. Review source curricula and compatible normalizer ranges explicitly.

A stock-model loading smoke check using the latest checkout's migration/load path (not a MickeyDuck-adapted run) is:

```sh
MICRODUCK_WARM_START=1 uv run train Mjlab-VelStand-Rough-Backlash-MicroDuck \
  --init-checkpoint hf://pollen-robotics/microduck-training/bundles/velstand/8l6w5drh_3998 \
  --env.scene.num-envs 64 --agent.max-iterations 5
```

This command was source-reviewed, not executed here. Pin the Hub revision before a reproducible training run. Do not combine `--init-checkpoint` with the separate resume/W&B checkpoint flags. Retain the bundle's teacher configuration when using its distillation recipe.

## CAD and actuator differences that matter

| Area | Current MickeyDuck export | Required adaptation |
|---|---|---|
| Joint convention | `L_*`, `R_*`, `neck_base`, `neck_pitch`, `head_yaw`, `head_roll`, `jaw`; zero is saved CAD pose | Explicit name permutation plus validated sign and zero offsets into upstream HOME convention. Candidate `neck_base→neck_pitch`, local `neck_pitch→head_pitch`, `jaw→mouth`; these are not physical calibration. Never feed URDF traversal order to the actor. |
| Actuators | 15 HD-1910 meshes; generic PyBullet position control | Feetech voltage/torque/friction/profiling/delay model. Measure delivered firmware response; XL330 gains and motor constants do not transfer directly. |
| Mass/inertia | 0.772871 kg **estimated**, with generic per-part box inertias | Actual moving assemblies, payloads, COM and inertias. Current upstream production MJCF sums to 0.820658 kg; these totals do not prove dynamic similarity. |
| Travel limits | Viewer exploration ranges ±45°, jaw ±30° | Measured physical ranges and policy-space conversion. Upstream hip yaw/roll and head roll ranges already differ; do not overwrite them blindly onto Feetech hardware. |
| Electronics/load | Original CAD NP-F/Pi Zero hardware | Decide and model the actual Pi 5 / three-battery / board placement or external power arrangement. Proposed layouts are not installed CAD parts. |
| Contacts | Convex hull for every CAD instance, self-collision disabled in demo | Foot contact geometry, friction and selected self-contact pairs. Hulls of open brackets can create false contacts. |
| Neck geometry | Source CAD retained; known discrepancy versus November print files | Resolve the manufactured revision before calibrating kinematics. |

The [replica HD1910 baseline](https://github.com/fanhao375/microduck-replica/blob/master/software/training/docs/hd1910-baseline.md) is useful actuator integration reference, not Pollen's official hardware and not a trained matching gait. It uses public LuwuDynamics 1910 M6 parameters, a 61/14 interface and original MicroDuck geometry/inertias. Its documented brief run is a plumbing test, explicitly not a walking policy. Port its actuator approach with tests into the selected code/layout revision; do not mix the old fork and latest checkpoint without checking compatibility.

## Proposed adaptation sequence

1. **Freeze a reproducible baseline.** Keep our old ONNX baseline and separately evaluate the production bundle. Record hashes, source revision/diff, HOME pose, action scale, control period, observation normalization and command delay. Use original-model frozen-policy rollouts to establish that inference parity works.
2. **Build a dedicated MickeyDuck MJCF/task.** Preserve upstream semantic joint names/order and policy interface. Replace FT geometry, link transforms, actual mass properties, collisions and actuator parameters. Keep upstream models untouched for A/B comparisons. The current URDF remains an inspection artifact until these facts are resolved.
3. **Test frozen weights on the adapted plant.** Evaluate standing, straight/lateral commands, turns and transitions. Record fall rate, velocity/yaw tracking error, foot slip, joint saturation, current/torque, base height/tilt and head tracking across seeds. This separates model/runtime mistakes from a real adaptation gap.
4. **Warm-start PPO only after those checks.** Introduce measured payload, COM, actuator and latency changes progressively; keep observation semantics fixed. Start with the 64-environment/5-iteration smoke check, then a bounded adaptation run. Compare small learning-rate candidates against the source setting using held-out scenarios; do not assume a numeric rate guarantees stability. If source behavior is used as an anchor, avoid anchoring actions that conflict with the new dynamics.
5. **Export and rehearse through the deployment path.** Use official ONNX export with normalization and verify PyTorch/ONNX action parity. Test the exact HD1910 controller and delay in CPU simulation before supported hardware checks. A plausible animation or finite simulation alone is not evidence of a usable gait.

No training-ready custom task or calibrated plant is claimed by this report. The next concrete implementation depends on confirmed joint signs/zeros, manufactured neck revision, and the final moving electronics/payload layout; the CAD source and placeholders cannot determine those facts.

## URDF preview check

The reported extra pink head was reproduced in the installed Ranch Hand URDF Editor 1.7.1 renderer by reloading the URDF while its STL requests were pending. Late callbacks retain geometry from the disposed model near the origin. A fresh load displays one head; independently, all 72 collision meshes match their source-coordinate bounds within 3.4e-9 m. This explains a display defect; it does not validate the assumed joint mechanics or masses.

Close the URDF Preview tab, then reopen the model. Separate `mickeyduck_visual_preview.urdf` and `mickeyduck_collision_preview.urdf` files are supplied for inspection; neither is a simulation model. Continue using `mickeyduck.urdf` for physics. The original head was not removed and the installed extension was not modified. Evidence is in `output/urdf-export/mickeyduck_description/evidence/` (`vscode-before.png`, `vscode-collisions.png`, `vscode-reload-race.png`, `geometry-audit.json`).
