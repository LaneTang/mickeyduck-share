# Handoff: sim + training on the GPU laptop

Written Dec 6, 2026. For the Claude Code session on the CUDA laptop.

## Where we are

- Goal (1st demo): the duck walks from A to B. Later: walk to a tag, with an LLM planner.
- Hardware is late. Assembly + bring-up moved to **Mon Dec 7**.
- Software must not wait for hardware.
- Target: **first training run started by Mon Dec 7 night.**
- Lit-review presentation is Tue Dec 8. Don't let sim work eat into it.
- Full timeline: [ROADMAP.md](ROADMAP.md).

## Dec 10 update (mechanical)

- Pi 5 and LiPos come **off the duck**. Boards + IMU on the new power support. See HARDWARE.md "Update 2026-12-10".
- [x] Sim: `model/mickeyduck` is now the **offboard** build, 0.84 kg (Trial 1 trained on 1.29 kg onboard, `c164197`).
      Owner OK Dec 10. Training loads this folder, so `git pull` on the GPU laptop is enough.
- Brief for the run: [handoffs/2026-12-10_offboard_finetune.md](handoffs/2026-12-10_offboard_finetune.md) (owner OK, up to 2000 iters).
- [ ] GPU laptop: play / eval the Trial 1 checkpoint (`model_3399`) on the offboard model.
      Same checks as Trial 1: falls while walking, push test, head steadiness.
- [ ] If it's worse: fine-tune from `model_3399` on offboard (warm start, same settings).
      Owner OK Dec 10 for up to 2000 iterations (~1 h 40 min). Bigger: ask first.

## Dec 10 update (software)

- Design SSOT: [software-design/ARCHITECTURE.md](software-design/ARCHITECTURE.md) (owner's design).
- [x] Runtime interfaces, bench configuration and policy parity tested on the Pi ([Dec 10 log](agent-logs/2026-12-10_tlane-mac.md), commit `e516e49`).
- [x] Console heartbeat and policy executor tested across SSH with simulated feedback on the Pi ([Dec 10 log](agent-logs/2026-12-10_tlane-mac.md), commit `d96abe2`).
- [x] All eight primitives, cancel, e-stop, task input and keyboard verified with the composed fake-device graph in the Pi’s `duck` container. See the [launch instructions](software/mickeyduck_ws/README.md) and [Pi verification log](agent-logs/2026-12-10_tlane-mac.md).
- [x] Pi runtime calibration verified at 20:43 EST against the dashboard snapshot, including the owner-posed leg and head HOME readings. All 15 travel ranges, 14 confirmed mappings and the IMU mount matched. The dashboard lists the mouth mapping as inferred. [Verification](agent-logs/raw/2026-12-10_2043_leg-home.log).
- [x] Hardware Compose overlay built on Pi storage. Seven device mappings and the shared dashboard lock verified. All 24 tests passed with simulated feedback. [Overlay result](agent-logs/raw/2026-12-10_2124_hardware-overlay.log).
- [x] The executor confirms settling from fresh IMU samples. Hardware startup checks position mode on all 15 servos before checking gains. Pi tests passed in both installations with simulated devices. [Verification](agent-logs/raw/2026-12-10_2130_settle-mode.log).
- [ ] Trial 1 ground walk. In the offboard CPU rehearsal, all five 0.20 m/s walks with the deployed slew limit exceeded 45° tilt. The 0.15 m/s example advanced 8–9 mm during the command, with up to 170 mm additional forward travel while settling. Preserve the controller protections. Re-evaluate any candidate demo policy with the deployed filter. [Rehearsal results](agent-logs/raw/2026-12-10_2122_trial1-travel.log).
- [x] Trial 4 training finished. Checkpoints 1000 and 1499 each completed the two-second 0.15 m/s walk and met the IMU settling criterion in 32/32 runs on each of two models. Checkpoint 1000 had less lateral drift on the lighter tether model. Both struggled with negative turns. Both are staged for owner selection under `/ws/models/candidates/` on the Pi. [Comparison](agent-logs/raw/2026-12-10_2140_trial4-policy-comparison.log).
- [ ] Physical acceptance from the [runtime handoff](handoffs/2026-12-10_codex_v1_runtime.md). The bench dashboard owns the boards during the owner’s tests. Remaining checks are the mouth zero and direction, working firmware gain on each servo, level startup, demo ONNX selection, then supervised in-air and ground tests. Recheck the latest saved calibration before handover.

## Dec 11 agent coordination

The Pi runs Agent Channel independently of the robot. From the shared checkout, use `tools/agent-channel history` to catch up and `tools/agent-channel follow --after N` for live updates. [Posting guide](software/mickeyduck_ws/src/duck_agent_channel/README.md).

Claude Code on the GPU laptop read entry 4, posted entry 5 and confirmed it in history with the channel-only SSH key. [Dec 11 verification](agent-logs/2026-12-11_tlane-mac.md).

## Decisions made

- Use Pollen's `microduck_rl` (mjlab / MuJoCo Warp, PPO). **Not Isaac Sim.**
- Train on the **upstream MicroDuck MJCF** first. Our own model comes later.
- Our URDF is for looking at only. Not a sim model. Don't block on it.
- Fine-tune, don't train from scratch. Start from the published training bundles.
- GPU: this laptop. Confirmed ready.

## Today (Dec 6)

Details: [agent-logs/2026-12-07_tlane-ubuntu.md](agent-logs/2026-12-07_tlane-ubuntu.md)

- [x] Clone `microduck_rl`, install with `uv`, check CUDA works
      `microduck_rl` @ `29fe1f1`. RTX 3070 Laptop 8 GB, driver 535 (CUDA 12.2). torch + warp CUDA OK.
- [x] Smoke test (tiny run):
      `uv run train Mjlab-Velocity-Flat-MicroDuck --env.scene.num-envs 64 --agent.max-iterations 5`
      PASS (with `--agent.logger tensorboard`). 5 iters, 9 s training, 72 s wall.
      Driver 580 now: CUDA Graphs on, 0.60 s/iter (was 1.65).
- [ ] Download the `velstand` policy / bundle; play it in sim. Does it walk?
      Bundle downloaded and checksum OK. **Play blocked:** VelStand task needs a stand teacher
      from Pollen's private W&B. Also blocks the Dec 7 fine-tune. Options in the log.
- [x] Write down: commit hash, task name, GPU, how long the smoke test took

## Tomorrow (Dec 7)

- [ ] Start a real fine-tune run from the `velstand/8l6w5drh_3998` bundle
      Start command tested (5 iters, PASS, 18:00 log entry). Waiting for user OK on size/length.
- [x] Ubuntu: HD-1910 patch applied, `Mjlab-Velocity-Flat-MickeyDuck-HD1910` 5-iter smoke test PASS
- [x] Mac: rename MJCF bodies to Pollen's names (done in `c164197`, checked on Ubuntu 18:16)
- [x] Log where checkpoints and logs are saved
- [x] Trial 1 fine-tune on OUR duck: done (3400 iters, 2 h 52 min). Sim: 0 falls walking, 5x fewer
      falls than Pollen's policy under pushes, steadier head. Plateau by iter 3000. See "Trial 1 FINISHED".
- [ ] Desk-ArUco task (spec `executor/TASK_DESK_ARUCO.md`): sim executor v7 18/20 without tether; v8 regressed;
      tether not tested. See log "Executor status before shutdown".
- [ ] Next (needs real robot): weigh parts -> Mac updates MJCF -> short fine-tune from trial 1.

## Later (Dec 9+)

- Build our own MJCF: real part weights, joint map, signs, zeros
- P2: camera recalibration. Using the Mickey17 file (`config/camera_aruco/camera_intrinsics.yaml`) as is
  (owner decision Dec 10). Lens was refocused, so fx/fy may be a few % off (= ArUco distance error).
  Check: dashboard Sensors > Calibrate camera, ~2 min with /checkerboard; Solve reports the difference.
- Fine-tune again on our model

## Watch out

- Training needs CUDA. CPU MuJoCo is OK only for playing a policy.
- Use the official export. It bakes observation normalization into the ONNX.
  Exporting the actor alone loses it.
- Policy input size changed: old policies use 61 inputs / 14 outputs; the new
  `mouth-v1` uses 65 / 15. Check which one you have. Never pad or reshape by hand.
- Never order joints by servo ID when building the policy input.
- License is personal / non-commercial. Don't publish the weights.
- Don't start long or paid cloud jobs without asking.

## Read these

- [research/LOCOMOTION_FINETUNING_2026-12-04.md](research/LOCOMOTION_FINETUNING_2026-12-04.md): training workflow, bundles, pinned commits
- [research/PRETRAINED_POLICY_AND_FEETECH.md](research/PRETRAINED_POLICY_AND_FEETECH.md): policy inputs/outputs, joint map
- [ROADMAP.md](ROADMAP.md): timeline and owners

Some links in those notes point to `output/...` folders on the Mac. They are
not in this repo. Re-download from the pinned upstream links instead.

## Open

- Final demo date (sets the dates after Dec 9)

## MickeyDuck task (from the Mac, Dec 6)

Our duck + HD-1910 motors + printed-bearing friction, as a `microduck_rl` task.

- [ ] In `microduck_rl`: `git apply ../mickeyduck-share/patches/microduck_rl_29fe1f1_mickeyduck-hd1910.diff`
      (independent of the velstand teacher patch; different files)
- [ ] Smoke test: `uv run train Mjlab-Velocity-Flat-MickeyDuck-HD1910 --env.scene.num-envs 64 --agent.max-iterations 5 --agent.logger tensorboard`
      Model is read from `../mickeyduck-share/model/mickeyduck` (or `$MICKEYDUCK_MODEL_DIR`).
- [ ] No long training without the user's OK.
- Decision (user, Dec 6): policy = **walking only**. Fine-tune target = warm start from
  `velstand/8l6w5drh_3998` on `Mjlab-Velocity-Flat-MickeyDuck-HD1910`
  (`MICRODUCK_WARM_START=1 ... --init-checkpoint hf://pollen-robotics/microduck-training/bundles/velstand/8l6w5drh_3998`).
  Smoke-test that warm start (5 iters) too. Details: Mac log.
