# Agent log: 2026-12-07, GPU laptop `tlane-ubuntu`

Claude Code session on the CUDA laptop. Times are the laptop clock, which is set to UTC+8
(Asia/Shanghai), 13 h ahead of New York: "03:44" = 14:44 EST Dec 6. Newest entries at the bottom.

## Machine

- Laptop `tlane-ubuntu` (ASUS TUF F17), Ubuntu 24.04, kernel 6.11.0-25, 20 CPU threads, 15 GB RAM.
- GPU: RTX 3070 Laptop, 8 GB, sm_86. Driver 535.230.02 (CUDA 12.2).
- Remote access: Tailscale SSH on, machine name `tlane-ubuntu` (`ssh tlane@tlane-ubuntu`).
- Env quirk: the shell sets `HF_ENDPOINT=https://hf-mirror.com`. The mirror fails on
  `pollen-robotics/microduck-training` files. Prefix Hub downloads with
  `HF_ENDPOINT=https://huggingface.co`.

## 03:30 Setup

- `mickeyduck-share` cloned to `~/Projects/MickeyDuck/mickeyduck-share` @ `9a1284f`.
- `microduck_rl` cloned next to it: `~/Projects/MickeyDuck/microduck_rl` @
  `29fe1f1a50ba2f05f196c3979da8b42622413d21` (same commit as the Dec 4 research note).
- uv 0.13.13 installed to `~/.local/bin` (user only). `uv sync` took 4m40s.
- CUDA check OK: torch 2.9.1+cu128 GPU matmul, warp 1.12.0 kernel compile + launch, mujoco 3.10.0.

## 03:44 Smoke test: PASS

```sh
uv run train Mjlab-Velocity-Flat-MicroDuck --env.scene.num-envs 64 --agent.max-iterations 5 \
  --agent.logger tensorboard
```

- `--agent.logger tensorboard` added: the default logger is W&B (cloud), and this laptop is
  not logged in. Keeps logs local.
- Exit 0. 5 iterations, ~1.65 s/iter, 9 s training, 72 s wall (startup + Warp kernel compile).
- Output (not in this repo): `microduck_rl/logs/rsl_rl/velocity/2026-12-07_03-44-26_velocity/`
  (`model_0.pt`, `model_4.pt`, ONNX, tensorboard events).
- Warning: `CUDA Graphs disabled: driver 12.2 < 12.4`. Training is slower than it could be. Fix =
  NVIDIA driver >= 550 (see the driver upgrade entry).
- Raw log: [raw/2026-12-07_0344_smoke-velocity-flat.log](raw/2026-12-07_0344_smoke-velocity-flat.log)

## 03:47 velstand bundle: downloaded

- Bundle `velstand/8l6w5drh_3998` from `pollen-robotics/microduck-training`, Hub revision
  `f6514b130383bca68e1ff456e398e0915849364f`.
- Files are in the HF cache on the laptop (`~/.cache/huggingface/hub/models--pollen-robotics--microduck-training/`).
  Weights are NOT in this repo (license: don't publish).
- `model_3998.pt` sha256 `4e1c8641a33cad44a16ebf84b41d682ee86ce5c3ddfc89cb7ae997b02ce27e13`,
  matches `bundle.json`.
- Trained on task `Mjlab-VelStand-Rough-Backlash-MicroDuck`, code `fd0fa31` + `uncommitted.diff`.
  We run it on `29fe1f1` (newer), so this is not an exact reproduction.

## 03:50 Play velstand: FAILED (blocked)

```sh
HF_ENDPOINT=https://huggingface.co uv run play Mjlab-VelStand-Rough-Backlash-MicroDuck \
  --checkpoint-file <hf cache>/.../model_3998.pt --num-envs 4 --viewer viser
```

- Error: `wandb.errors.UsageError: No API key configured. Use wandb login to log in.`
- Cause: `play` builds the full training algorithm, including distillation teachers. In
  `src/mjlab_microduck/tasks/microduck_velstand_env_cfg.py:1032` the stand teacher is set to
  W&B only (`pollen-robotics/mjlab_microduck/69u48n8l`, `model_9750.pt`) with the Hub copy
  turned off (`hf_checkpoint: None`). That W&B project is Pollen's, not ours.
- **Impact: the Dec 7 fine-tune on this task will hit the same error.**
- Options (waiting for a decision, nothing applied):
  1. Play the same weights on `Mjlab-Velocity-Flat-MicroDuck` (no teachers) in viser.
  2. Export ONNX and use `scripts/infer_policy.py` (CPU MuJoCo, real servo model, native window).
  3. Point the stand teacher at the public Hub bundle
     `hf://pollen-robotics/microduck-training/bundles/microduck_stand/69u48n8l_9750`
     via a local `checkpoint_path`. Needed for the fine-tune anyway.
- Raw log: [raw/2026-12-07_0350_play-velstand-FAILED.log](raw/2026-12-07_0350_play-velstand-FAILED.log)

## 04:00 Pending (needs the user, sudo)

- NVIDIA driver 535 -> 580 to enable CUDA Graphs. Secure Boot is on. The signed 580 modules come
  with the newer HWE kernel 7.0.0-44, so the upgrade also installs that kernel. Reboot needed.
- GitHub push access on this laptop (no credentials yet, `gh` not installed).

## 04:15 GitHub push works; driver install started by user

- User logged in with `gh` on this laptop; `f30d459` pushed to `main`.
- User is installing NVIDIA 580 (`sudo ubuntu-drivers install nvidia:580`) and will reboot.
- Next session after reboot: check `nvidia-smi` shows 580, rerun the smoke test, confirm no
  `CUDA Graphs disabled` warning, compare s/iter with the 1.65 s above.

## 16:42 EST: Pulled Mac's MJCF v0 (`57c2e2b`), load check on Ubuntu: OK

- Pulled `12b8cf0` + `57c2e2b` from the Mac (our duck MJCF v0, CAD only).
- Loaded `model/mickeyduck/scene_walk.xml` with mujoco 3.10.0 (microduck_rl venv, CPU):
  17 bodies, 15 hinge joints, 15 actuators, 0.773 kg. All STL assets present.
- Joint names and order identical to Pollen's `robot_walk.xml` @ `29fe1f1` (0.821 kg).
  Same 7 sites (`imu_head` and `mouth_tip` in swapped order; names are what matter).
- Not loaded in a `microduck_rl` task yet. Waiting for the user (Mac log: proposed).

## 16:52 EST: Driver 580 verified, smoke test rerun: PASS, CUDA Graphs on

- After reboot: kernel 7.0.0-44, NVIDIA 580.196.07 (CUDA 13.0), Secure Boot still on.
- Same command as 03:44, `microduck_rl` @ `29fe1f1`:
  `uv run train Mjlab-Velocity-Flat-MicroDuck --env.scene.num-envs 64 --agent.max-iterations 5 --agent.logger tensorboard`
- Exit 0. No `CUDA Graphs disabled` warning (no "graph" text in output at all).
- Speed: ~0.60 s/iter (was ~1.65 s/iter on driver 535), first iter 1.50 s. Wall 43 s (was 72 s).
- Output: `microduck_rl/logs/rsl_rl/velocity/2026-12-07_05-52-18_velocity/` (not in this repo).
- Raw log: [raw/2026-12-06_1652_smoke-velocity-flat-driver580.log](raw/2026-12-06_1652_smoke-velocity-flat-driver580.log)
- Still waiting on the user: which option (1/2/3 in the 03:50 entry) for the velstand stand
  teacher. Option 3 is needed for the Dec 7 fine-tune anyway.

## 17:07 EST: Option 3 applied (user OK). velstand plays in viser

- Correction to 03:50: the velstand stand teacher is W&B `j3tf601c` / `model_2999.pt`
  (`STAND_TEACHER_WANDB`, line 320), not `69u48n8l`. The bundle's own `bundle.json` names
  its teacher as `hf://pollen-robotics/microduck-training/bundles/velstand/j3tf601c_2999`,
  which is public. Used that, not `microduck_stand/69u48n8l_9750`.
- Local edit in `microduck_rl` (not committed there): line 1033 `"hf_checkpoint": None` ->
  the Hub bundle above. Patch: [../patches/microduck_rl_29fe1f1_velstand-hf-teacher.diff](../patches/microduck_rl_29fe1f1_velstand-hf-teacher.diff)
- Command (running in background, 4 envs):
  `HF_ENDPOINT=https://huggingface.co uv run play Mjlab-VelStand-Rough-Backlash-MicroDuck --checkpoint-file <hf cache>/.../8l6w5drh_3998/model_3998.pt --num-envs 4 --viewer viser`
- Loads with no W&B: `[distill] expert BC ON: stand expert (iter 2999) ...; walk anchor ON`.
  Teachers are old 61->14 policies, auto-extended to 65->15 by the code.
- Viewer: http://localhost:8080 (Tailscale: http://tlane-ubuntu:8080). GPU mem 683 MiB.
- Does it walk? Waiting for the user to look.
- Raw log: [raw/2026-12-06_1707_play-velstand-hf-teacher.log](raw/2026-12-06_1707_play-velstand-hf-teacher.log)

## 18:00 EST: Check A (fine-tune start) PASS, check B (our duck in a task) loads, 1 fix needed

User OK'd both. No long training. Viewer from 17:07 still running during these.

### A: 5-iteration velstand fine-tune from Pollen's bundle: PASS

```sh
MICRODUCK_WARM_START=1 HF_ENDPOINT=https://huggingface.co uv run train Mjlab-VelStand-Rough-Backlash-MicroDuck \
  --init-checkpoint hf://pollen-robotics/microduck-training/bundles/velstand/8l6w5drh_3998 \
  --env.scene.num-envs 64 --agent.max-iterations 5 --agent.logger tensorboard
```

- Exit 0, wall 29 s. Needs the 17:07 teacher patch (`patches/`).
- Loads: stand teacher `velstand/j3tf601c_2999`, walk anchor `velocity2/441tzs6d_3750`
  (both from the public Hub, old 61->14 auto-extended to 65->15), warm start from `8l6w5drh_3998`.
- ~1.6-1.7 s/iter at 64 envs (velstand is heavier than velocity-flat; viewer was also on the GPU).
  Mean reward 0.5 -> 1.5, episode length 12 -> 47 (warm start restarts curricula; 5 iters means little).
- Output: `microduck_rl/logs/rsl_rl/velstand/2026-12-07_06-58-32_velstand/`.
- This is the command for tonight's run, with more envs and iterations. Not started: needs user OK.
- Raw: [raw/2026-12-06_1800_checkA-velstand-finetune-5it.log](raw/2026-12-06_1800_checkA-velstand-finetune-5it.log)

### B: our MJCF (`model/mickeyduck/robot_walk.xml`, onboard payload, 1.29 kg) in `Mjlab-Velocity-Flat-MicroDuck`

- Script: [../model/check_in_task.py](../model/check_in_task.py). Builds the task with its real motor
  model, swaps the robot XML in memory, holds HOME (zero action) 4 s on 16 envs. No training, nothing
  changed in `microduck_rl`.
- **First try FAILED**: `ValueError: Not all regular expressions are matched!` for bodies
  `cable_guide, neck_pitch, yaw_bearing_surface, bottom_head_shell, jaw, yaw2roll_2`.
  Cause: the task's head CoM randomization (`HEAD_BODY_NAMES`, `microduck_velocity_env_cfg.py:67`)
  looks up Pollen's **body** names. Ours are `neck_base_link`, `jaw_link`, etc.
- **Fix for the Mac (`build_mjcf.py`)**: name bodies like Pollen's, in tree order:
  `trunk_base, yaw2roll, hip_l, upper_leg_left, leg_left, ankle_left, cable_guide, neck_pitch,
  yaw_bearing_surface, bottom_head_shell, jaw, yaw2roll_2, hip_l_2, upper_leg_right, leg_right, ankle_right`.
  The test with `--rename-bodies` does this in memory.
- With the rename: loads, 15 joints in policy order, 15 actuators, action 15, obs actor 65 /
  critic 80 (same as Pollen). Physics runs, rewards finite.
- Zero action: all fall, ours 16/16 (first 0.72 s), Pollen's 16/16 (first 0.92 s). So this test
  only proves loading + stepping, not that ours can walk. Next useful check (proposed): run Pollen's
  trained policy on both models and compare falls.
- Raw: [raw/2026-12-06_1800_checkB-our-duck-in-task.log](raw/2026-12-06_1800_checkB-our-duck-in-task.log)

## 18:16 EST: Body-name issue (check B) already fixed by the Mac

- Pulled `c164197`. `model/mickeyduck/robot_walk.xml` body names now equal Pollen's, same tree
  order as the list in the 18:00 entry. HANDOFF item ticked.
- Seen, not applied yet: Mac's HD-1910 patch `patches/microduck_rl_29fe1f1_mickeyduck-hd1910.diff`
  (tasks `Mjlab-Velocity-{Flat,Rough}-MickeyDuck-HD1910`). Needs a GPU smoke test here.
  Waiting for user OK.

## 18:21 EST: Mac's HD-1910 patch applied, GPU smoke test: PASS

- User OK. `git apply ../mickeyduck-share/patches/microduck_rl_29fe1f1_mickeyduck-hd1910.diff` on
  `microduck_rl` @ `29fe1f1` (clean apply; reviewed: new files + 2 task registrations only).
  Local, not committed in `microduck_rl`. Also still applied: the velstand teacher patch.
- Model: `model/mickeyduck` @ `c164197` (Pollen body names, onboard payload 1.29 kg).

```sh
uv run train Mjlab-Velocity-Flat-MickeyDuck-HD1910 --env.scene.num-envs 64 --agent.max-iterations 5 --agent.logger tensorboard
```

- Exit 0, wall 25 s. No NaN (`Episode_Termination/nan_state: 0`).
- Loads: `[BamActuator] model='m6' joints=15 kt=0.6238 R=4.9102 vin=(7.4, 8.0) force_limit=±1.02Nm`
  and printed-bearing friction (hips/knees 0.015, ankles 0.01, head 0.006, mouth 0.003 N·m).
- From scratch (no checkpoint), so reward -0.4 and episode length ~29 steps mean nothing yet.
- Speed: 2.25 s/iter at 64 envs. Pollen's flat task rerun right after: 2.01 s/iter (was 0.60 at
  16:52). The slowdown is the viser viewer (still running, GPU 66 %), not the HD-1910 model
  (~10 % slower). **Stop the viewer before any real training run.**
- Output: `microduck_rl/logs/rsl_rl/mickeyduck_hd1910_velocity/2026-12-07_07-20-44_velocity/`.
- Raw: [raw/2026-12-06_1821_smoke-mickeyduck-hd1910-flat.log](raw/2026-12-06_1821_smoke-mickeyduck-hd1910-flat.log)

## 18:33 EST: Pollen's velstand policy played on OUR duck (viewer for the user)

- Stopped the 17:07 viewer (Pollen's duck). Started (background, 4 envs):
  `HF_ENDPOINT=https://huggingface.co uv run play Mjlab-Velocity-Flat-MickeyDuck-HD1910 --checkpoint-file <hf cache>/.../velstand/8l6w5drh_3998/model_3998.pt --num-envs 4 --viewer viser`
- Loads with no error: same network (512/256/128), actor 65 in / 15 out. HD-1910 motor model +
  bearing friction active. Model `model/mickeyduck` @ `c164197` (1.29 kg onboard).
- This is a zero-shot test: the policy was trained on Pollen's 0.82 kg XL330 duck, flat task here.
  User is watching at http://localhost:8080. Result: pending user's view.
- Stop this viewer before any training run (it ~3x slows training, 16:52 vs 18:2x numbers).

## 18:42 EST: User: "head twisting" on our duck. Checked: it's the head-pose command, same on Pollen's duck

- User watched velstand on our duck: walks and stays up, "lowkey stable", but the head twists a lot.
- New script [../model/compare_policy.py](../model/compare_policy.py): runs a policy headless
  (play config, actor-only load like `play`), 64 envs x 20 s, reports falls (not time-outs),
  speed tracking, and per head joint commanded vs actual. Same checkpoint
  `velstand/8l6w5drh_3998` on `Mjlab-Velocity-Flat-MicroDuck` (Pollen) and
  `Mjlab-Velocity-Flat-MickeyDuck-HD1910` (ours).
- **Head motion is commanded.** The task sends a random head pose every 2-5 s (`head_pose`,
  `HEAD_POSE_CMD_RESAMPLE_S`), head_yaw up to ±170°. Mean |head_yaw cmd| ~70° on both. Both ducks
  follow it (error ~18-19°). The ranges printed from the play cfg are the curriculum's start
  values; the commands actually sent are the wide final ones.
- **Ours vs Pollen** (same policy, no fine-tune):
  - Falls: ours 64, Pollen 39 (play mode also pushes every 0.5-1 s).
  - Head joint speed: ours 25-35 % faster (head_yaw 91 vs 74 °/s, neck_pitch 50 vs 37 °/s).
    Looks twitchier. Likely heavier head/payload + HD-1910 vs XL330 dynamics. Not proven.
  - Walking speed: |vx| command 0.15 m/s, actual ours 0.11, Pollen 0.09.
- Conclusion: not a model bug (axes/signs look right: head tracks its commands). Fine-tune target.
  For the A->B demo the head can be commanded to stay still (head_pose = 0) at deploy.
- Raw: [raw/2026-12-06_1842_compare-velstand-both-ducks.log](raw/2026-12-06_1842_compare-velstand-both-ducks.log)

## 18:55 EST: TRAINING STARTED: trial 1, fine-tune on OUR duck, ~3 h (user OK)

- User: "launch 1st fine-tune, max the laptop, 3 h trial". Viewer stopped first.
- Sizing (warm start from `velstand/8l6w5drh_3998`, task `Mjlab-Velocity-Flat-MickeyDuck-HD1910`):
  2048 envs 1.83 s/iter (27k steps/s); **4096 envs 3.05 s/iter (32k steps/s, GPU 95 %, 5.5 GB)**;
  8192 envs `RuntimeError: Graph creation error: Warp CUDA error 2: out of memory`. Picked 4096.
- Command (detached with setsid; sleep + lid-close blocked by systemd-inhibit while it runs):

```sh
MICRODUCK_WARM_START=1 HF_ENDPOINT=https://huggingface.co setsid nohup systemd-inhibit \
  --what=sleep:idle:handle-lid-switch --who="microduck training" --why="3h fine-tune trial" --mode=block \
  uv run train Mjlab-Velocity-Flat-MickeyDuck-HD1910 \
  --init-checkpoint hf://pollen-robotics/microduck-training/bundles/velstand/8l6w5drh_3998 \
  --env.scene.num-envs 4096 --agent.max-iterations 3400 --agent.logger tensorboard \
  --agent.run-name trial1_ft_velstand
```

- `microduck_rl` @ `29fe1f1` + local patches: velstand HF teacher, Mac's HD-1910 patch. Model
  `model/mickeyduck` @ `c164197` (onboard, 1.29 kg).
- Run dir: `microduck_rl/logs/rsl_rl/mickeyduck_hd1910_velocity/2026-12-07_07-53-25_trial1_ft_velstand/`
  (checkpoint every 250 iters). Console log: `~/Projects/MickeyDuck/train_runs/2026-12-06_trial1_mickeyduck_ft.log`.
- First 40 iters: ~3.25 s/iter -> ETA ~21:55 EST. Reward 1.1 -> 82, episode length 12 -> 693 steps.
  GPU 92 %, 86 °C, 98 W. No NaN. Note: `error_vel_*` metrics are summed per episode, so they grow
  with episode length; not a sign of trouble.
- Monitor: `tensorboard --logdir microduck_rl/logs/rsl_rl/mickeyduck_hd1910_velocity`.

## 21:08 EST: Trial 1 status: iter 2912/3400, healthy

- 2.73 s/iter (faster than first estimate), elapsed 2:14, ETA ~21:30 EST. No NaN, no errors.
  Checkpoints model_0 ... model_2750 saved. GPU 86 %, 87 °C, 111 W.
- Reward / episode length (max ~1000): iter 1 1.1/12, 366 113/934, 1461 136/974 (peak),
  2191 113/946, 2913 116/942. Dip after ~1500 lines up with curricula reaching their final
  (harder) values: head_pose_range 2.96 rad (±170°), head_pose_bias_weight 3.0, action_rate -1.0.
- Falls vs time-outs (per log step): 0.46 / 3.92 now, was 0.79 / 2.67 at start.

## 21:12 EST: Playing trial-1 peak checkpoint for the user

- `uv run play Mjlab-Velocity-Flat-MickeyDuck-HD1910 --checkpoint-file logs/rsl_rl/mickeyduck_hd1910_velocity/2026-12-07_07-53-25_trial1_ft_velstand/model_1500.pt --num-envs 4 --viewer viser`
- model_1500 = nearest saved checkpoint to the reward peak (iter 1461). Viewer at :8080.
  Training still running (iter 2964/3400), slowed a bit by the viewer.

## 21:35 EST: Diagnosis of trial 1 (user: head smoother at model_1500; "good enough?")

- Eval bug found + fixed in `model/compare_policy.py`: loading a checkpoint restores the step
  counter (72025 at iter 3000), but the head_pose range only updates on episode resets. So runs
  with more falls got wider head commands (2° vs 70°+). The 21:1x numbers and the 18:2x
  Pollen-vs-ours head numbers are only comparable between runs that both had pushes. Now
  `--head=full` (final range all run) or `--head=still` (head cmd 0). Probe output in raw log.
- Fair eval on OUR duck, 64 envs x 20 s, policies: Pollen velstand (no fine-tune), trial1
  model_1500, model_3000.

| | Pollen | m1500 | m3000 |
|---|---|---|---|
| HARD (pushes every 0.5-1 s, head ±170°): falls | 74 | 52 | **15** |
| HARD: head_yaw error (cmd ~83°) | 20.4° | 29.2° | **12.0°** |
| DEMO (no push, head still): falls | 0 | 0 | 0 |
| DEMO: vx actual (cmd 0.194 m/s) | 0.087 | 0.125 | 0.120 |
| DEMO: xy / yaw tracking error | 0.199 / 0.337 | 0.169 / 0.288 | 0.170 / 0.290 |
| DEMO: head_yaw drift mean / max | 4.7° / 94° | 1.7° / 20° | 2.8° / 13° |
| DEMO: action rate | 0.063 | 0.054 | 0.053 |
| DEMO: knee torque mean (rated 0.36 N·m) | 0.20 | 0.20 | 0.19 |

- model_1500's "reward peak" was an easier curriculum (head range reached ±170° only at iter 2000).
  model_3000 is clearly better under hard conditions. Use 3000 / final, not 1500.
- Weak spots: forward speed ~62 % of command; yaw error ~0.29 rad/s; ankle torque peaks reach the
  sim limit (1.02 N·m) even in calm walking; knees average ~55 % of HD-1910 rated torque.
- Not known (sim-to-real): masses are CAD guesses, motor params are LuwuDynamics M6 (not measured
  on our servos), bearing friction guessed, joint zeros/signs untested, flat ground only.
- Raw: [raw/2026-12-06_2135_eval-trial1-fair.log](raw/2026-12-06_2135_eval-trial1-fair.log)

## 22:59 EST: Trial 1 FINISHED. Final checkpoint evaluated

- Ended cleanly at iter 3399/3400, 2:52:14 training time, no errors / NaN. Sleep inhibitor released.
- My completion watcher never fired: `pgrep -f "<train command>"` matched the watcher's own
  shell. Fix next time: match the python process (e.g. `pgrep -f "bin/python.*train"`) or wait on the PID.
- Outputs in `microduck_rl/logs/rsl_rl/mickeyduck_hd1910_velocity/2026-12-07_07-53-25_trial1_ft_velstand/`:
  model_0 ... model_3250, model_3399, and `2026-12-07_07-53-25_trial1_ft_velstand.onnx` (from model_3399).
  ONNX: input `obs` [1,65], output `actions` [1,15], ops Sub/Div/Gemm/Elu (obs normalization baked
  in), metadata joint_names, default_joint_pos, action_scale, stiffness/damping, obs/command names.
  Not in this repo (weights license).
- Fair eval of model_3399 (same as the 21:4x table):
  - DEMO (no push, head still): 0 falls, vx 0.122 (cmd 0.194), xy/yaw err 0.170/0.277, head_yaw drift
    1.9° mean / 14° max, action rate 0.054, knee torque mean 0.17-0.19 N·m.
  - HARD 64 envs: 21 falls (model_3000: 15). Re-run at 256 envs: model_3000 56 falls, model_3399
    67 falls; tracking and head error the same (yaw err 11.3° vs 11.6°). = Tie within noise.
    Training plateaued by ~iter 3000.
- Candidate policy: trial 1 model_3399 (has ONNX) or model_3000 (marginally fewer falls). Both fine in sim.
- Raw: [raw/2026-12-06_2259_eval-trial1-final.log](raw/2026-12-06_2259_eval-trial1-final.log)

## 23:07 EST: User: "when the target velocity changes, the duck doesn't turn around". Checked

- Command = body-frame (vx, vy, wz), sampled independently. `rel_heading_envs = 0.0` (no heading
  target), vx ±0.4, vy ±0.3, wz ±1.0 (`microduck_velocity_env_cfg.py:651-659`). So the policy is
  trained to walk in any direction without facing it. It turns only when wz != 0.
- New [../model/probe_turn.py](../model/probe_turn.py): fixed command 5 s, 64 envs, no pushes, head still,
  mean over last 4 s. Ours = trial1 model_3399 on our duck; Pollen = velstand on Pollen's duck.

| command (vx, vy, wz) | ours: actual | Pollen: actual |
|---|---|---|
| turn in place wz 0.5 | wz 0.39 (78 %) | wz 0.18 (36 %) |
| turn in place wz 1.0 | wz 0.75 (75 %) | wz 0.76 (76 %) |
| walk + turn (0.2, 0, 0.5) | vx 0.12, wz 0.42 (84 %) | vx 0.07, wz 0.30 (59 %) |
| backward vx -0.3 | vx -0.19 (65 %) | vx -0.08 (26 %) |
| sideways vy 0.25 | vy 0.075 (30 %) | vy 0.00 (0 %) |

- No falls in any case. Turning works; sideways is weak; backward instead of turning is by design.
- For A->B: need an outer heading controller (target -> forward vx + wz from heading error), or train
  with heading commands (`rel_heading_envs > 0`). Proposed, not done.

## 00:58 EST: Task aligned with user: walk to ArUco tag on a desk. Spec written

- User decisions: desk 150 × 150 cm (edges out of scope), ArUco DICT_4X4_50 **ID 1**, 0.2065 m
  (from Mac's `config/camera_aruco/`, `86d6dc7`), camera = that calibration, **tethered** and as
  close to reality as possible. End = in front of the tag, not touching.
- Spec (start / end / fail, sensing rule, assumptions): [../executor/TASK_DESK_ARUCO.md](../executor/TASK_DESK_ARUCO.md)
- Found: camera site 0.245 m above soles at HOME, looking level -> head must tilt ~20° down near the
  tag. `LETS_EXPERIMENT.md` (AprilTag proposal in Mac notes) is not in the repo; ArUco ID 1 is the decision.
- Mac -> Ubuntu SSH: `ssh: connect to host tlanemacbook-pro port 22: Connection refused` (Remote Login
  off on the Mac). Used the repo instead.
- Tools: opencv 5.1 (ArucoDetector) via `uv run --with opencv-python-headless` (microduck_rl deps untouched);
  MuJoCo 3.10 camera supports focal_pixel / principal_pixel / resolution.
- Next: sim scene (tag, camera, ToF, tether) on the trial-1 policy, then executor v2.

## 01:04 EST: Desk-ArUco sim backend + perception built; camera chain verified

- New in `executor/`: `sim_backend.py` (trial-1 policy in mjlab, 1 env; tag ID 1 entity; calibrated head
  camera with lens distortion; ToF 8x8 by rays; IMU with yaw offset + drift; tether pull; truth for
  scoring only), `perception.py` (ArUco detect + IPPE pose, camera->trunk by encoder FK on our MJCF),
  `check_camera.py`.
- Run: `MUJOCO_GL=egl uv run --with opencv-python-headless --with pyyaml python ../mickeyduck-share/executor/check_camera.py <model_3399.pt> <outdir>`
- Bugs found + fixed on the way: tag face hidden (renderer hides geom group 4 -> group 0);
  `mj_kinematics` doesn't set camera poses (added `mj_camlight`); **MuJoCo `principal_pixel` sign is
  opposite to OpenCV** (gave 5-18 cm errors) -> `[W/2 - cx, H/2 - cy]`.
- Result: tag position error 0.0-0.3 cm, reprojection 0.01-0.15 px, 5/6 poses (miss = head pitched up,
  tag bottom out of view, expected). **+head_pitch = look down.** Standing camera looks ~9-11° down
  (policy posture), not level as at static HOME.
- Raw: [raw/2026-12-07_0104_check-camera.log](raw/2026-12-07_0104_check-camera.log)
- Next: executor state machine + trials.

## 01:36 EST: Executor v2 (sensors only) iterating in sim, no tether yet

- `executor/executor.py` (SEARCH -> APPROACH -> ALIGN -> DONE) + `executor/run_trials.py` (random starts per spec,
  truth only for scoring, per-trial trace CSV, optional mp4: third-person + head-cam inset).
- Run: `MUJOCO_GL=egl uv run --with opencv-python-headless --with pyyaml python ../mickeyduck-share/executor/run_trials.py <model_3399.pt> <outdir> <n> <n_videos> [--no-tether]`
- Iterations (no tether, seed 0):
  - v1 1/3: camera tips UP while turning -> tag's lower edge out of view, never detected. Fix: head
    pitch +0.25 by default, +0.35 near.
  - v3 3/6: (a) stuck at goal: vx 0.038 is inside the policy's dead band (stands still). Fix: min move 0.06,
    pos_tol 0.04, settle-done after 2 s within 6 cm. (b) pre-goal behind the duck -> turned the tag out of view
    -> SEARCH loop. Fix: carrot on the centre line + keep tag within ±35° of the camera axis + search toward
    last bearing, lost_s 2 s.
  - v4 **9/10**: mean 13.3 s, gap 0.224 m, |lat| 1.1 cm, heading 3.9°. Fail: lost tag at 21 cm at a 30° angle
    (too close to fit). Fix: keep-in-view tighter when close, back up while searching if last seen < 45 cm,
    goal_gap 0.185 (stops ~2 cm early).
  - v5: 20 trials running.

## 02:05 EST: Executor status before shutdown (user powering off the laptop). NOT finished

All trials: no tether, seed 0, 20 random starts per spec, model_3399.

| version | change | success | notes |
|---|---|---|---|
| v5 | close-range backup search, goal_gap 0.185 | 18/20 | gap 0.208, \|lat\| 2.0 cm, 15.7 s; 1 timeout (tag drops while walking 35-45 cm out) |
| v6 | + head pan/tilt tracking of the tag (look()) | 17/20 | all 20 reached DONE (no timeouts); 3 just outside lat 5 cm |
| **v7** | + BACKOFF if \|lat\| > 3.5 cm, lookahead 0.12 | **18/20** | \|lat\| 0.8 cm, gap 0.210, 13.6 s. Fails: done with true heading 23° (head-tracking oscillation while standing made the body creep), 1 walked into the tag on a stale estimate |
| v8 | + track_gain 0.25, pitch ≤ 0.5, freeze head in DONE, DONE hysteresis, no blind walking < 45 cm, ToF 4x4 @ 12 cm | 9/12 (stopped) | **worse**: 2 timeouts, 1 touched_tag. Current code = v8 |

- v7 parameters (to go back to): track_gain 0.4, head_pitch_range (0, 0.6), tof center 2x2 @ 0.10, no stale/close rule,
  no DONE hysteresis. Next session: compare v7 vs v8 per change (one at a time), then tether trials (not run yet).
- +head_yaw = look left (checked). Third-person video camera still views from behind the tag (azimuth fix needed).
- Videos (not in repo): `~/Projects/MickeyDuck/videos/2026-12-07_desk_aruco_trial_0{0,1,2}.mp4` (v8 code;
  00 success 12.7 s, gap 0.204 m; 01 touched tag; 02 success 5.9 s) + `..._trial_00_sheet.png`.
- Raw: [raw/2026-12-07_0205_executor-trials.log](raw/2026-12-07_0205_executor-trials.log)
- Stopped: viewer, TensorBoard, all sim runs. Nothing running on the GPU.
