# Handoff: fine-tune the walk policy on the offboard model (Dec 10)

For a Claude session on the Mac that drives the GPU laptop over SSH.
Owner OK given Dec 10 for this run. Demo (real walk) is **Dec 11**, so the policy is needed tonight.

## Why

- Pi 5 and LiPos are now **off the duck** (HARDWARE.md, "Update 2026-12-10").
- `model/mickeyduck` is now the **offboard** build: 0.84 kg. Trial 1 trained on the onboard build: 1.29 kg (`c164197`).
- Training loads `model/mickeyduck` from this repo (`mickeyduck_constants.py`: `../mickeyduck-share/model/mickeyduck`
  or `$MICKEYDUCK_MODEL_DIR`). So `git pull` there = new model.

## Access

- GPU laptop: `tlane@tlane-ubuntu` (Tailscale, 100.72.237.27). RTX 3070 8 GB.
- This Mac's key was refused on Dec 10 ("Permission denied (publickey,password)"). The owner sets up SSH.
  Never type a password for the owner.
- Repos there: `~/Projects/MickeyDuck/microduck_rl` and `~/Projects/MickeyDuck/mickeyduck-share`.
- Run long jobs in `tmux` or `nohup` so they survive the SSH session.

## Steps

1. Check the GPU is free (`nvidia-smi`, no other `train`/`play` running).
2. `cd ~/Projects/MickeyDuck/mickeyduck-share && git pull`.
   Check: `model/mickeyduck/build_report.json` says `"payload": "offboard"`, total ~842 g.
3. Smoke test, 5 iterations (from `microduck_rl`):
   `uv run train Mjlab-Velocity-Flat-MickeyDuck-HD1910 --env.scene.num-envs 64 --agent.max-iterations 5 --agent.logger tensorboard`
4. Baseline: evaluate Trial 1 `model_3399` on the new model. Same checks as Trial 1
   (falls while walking, push test, head steadiness; `model/compare_policy.py`).
   Checkpoint: `logs/rsl_rl/mickeyduck_hd1910_velocity/2026-12-07_07-53-25_trial1_ft_velstand/model_3399.pt`.
   Also record a short sim walk video: it is the demo backup.
5. Fine-tune, warm start from Trial 1 `model_3399`, same settings as Trial 1 except length:
   ```
   uv run train Mjlab-Velocity-Flat-MickeyDuck-HD1910 \
     --init-checkpoint <Trial 1 model_3399 (local)> \
     --env.scene.num-envs 4096 --agent.max-iterations 2000 --agent.logger tensorboard \
     --agent.run-name trial2_ft_offboard
   ```
   Trial 1 used `--init-checkpoint hf://...` (a bundle). Check which form a local checkpoint needs
   before launching; run a 5-iteration test with it first.
   Expect ~1 h 40 min (Trial 1: 3400 iters in 2 h 52 min). Owner OK covers up to 2000 iterations.
   Anything bigger: ask first.
6. Evaluate the result like step 4. Compare with the baseline. Export ONNX (65 in -> 15 out).
7. Copy the chosen ONNX to the Pi: `mickey@100.71.225.97:~/mickeyduck/models/`.
   Never push `.onnx` / `.pt` to this repo (license).

## Report

- Log to `agent-logs/YYYY-MM-DD_<machine>.md` with exact commands, run dir, times, eval numbers. Commit and push.
- Tick the items in HANDOFF.md "Dec 10 update".
- On errors: show the owner the error before trying fixes.

## Not covered by this run

- Real joint zeros / signs and IMU direction must match the model. That is calibration on the robot.
- Masses are still estimates (plastic density guess). Weighing comes after the demo.
