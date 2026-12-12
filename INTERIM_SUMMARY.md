# MickeyDuck interim summary

Written Dec 11, 2026. The project is paused. This lists the problems we hit and what we learned.
Details and raw data: [Dec 11 log](agent-logs/2026-12-11_tlane-mac.md), `agent-logs/raw/`.

## Goal and where it stands

Goal: the duck walks from A to B, then an LLM planner walks it to an ArUco tag.

- **Sim:** trials 1, 4 and 6 walk in MuJoCo.
- **Real duck:** no policy walked on the ground. Best result: trial 4 `model_1499` at P 5 stood about 25 s while held level.
- **Planner:** the harness is built and runs in sim. No real-robot episode finished.

## 1. Sim-to-real gap (main blocker)

- The real servos are much softer than the sim. At P 5 a joint sags about 4° under load; the sim is about 8–10× stiffer.
- The policies ask for 600–1200 °/s per joint. The dashboard caps at 344 °/s, and every leg joint hit the cap before falls.
- **Trial 6** (trained at P 32): 9 ground runs, all failed to stand at zero command (each fell or was auto-stopped within 10 s). In the air it steps all the time, even at zero command.
- **Trial 4** (trained at P 5): one stable run (25 s). Other runs fell or oscillated. P 16 made it worse.
- How the sim's `kp` maps to the servo P register is still unclear.
- The offboard model (0.84 kg) changed the robot: Trial 1 falls under pushes went from 21 to 42 of 64.

## 2. Power (hardware)

- The right-leg board lost power under fast motion at least 4 times. Each loss resets P to 32 and drops torque, so one leg ends up stiffer than the other.
- 09:31: all 15 servos dropped at once; bus voltage fell from 7.4 to 7.0 V.
- 09:55: IMU and ToF dropped out. 09:56: servo 14 went silent.
- Likely cause: battery or power wiring sag under load. Not fixed.
- Working P resets to 32 on every power-up, so it must be set again after each reset.

## 3. Sensors

- ToF (VL53L0X): broken or timing out.
- Mouth servo (ID 34) goes silent and trips the sensor fault. Workaround: `DUCK_IGNORE_MOUTH=1`.
- At HOME on the table the duck rests 14–25° nose-down, so a person must hold it level to pass the start check.
- Camera is mounted rolled 90°; ArUco distance has about 0.5 cm bias.

## 4. Tools and process

- The dashboard web page sends its slider values every 200 ms while a policy is live. This overrode script commands (vx 0.02, vy 0.03) in several runs. Close the tab during scripted runs.
- The dashboard and the ROS graph both use the servo boards. Only one can run at a time.
- The dashboard kept run status in memory only. A restart lost one run's data.
- Several people and agents drove one robot. A policy was swapped mid-session without notice.
- The Pi's controller and executor code is newer than any branch in the repo.
- The Pi rebooted around 09:01 and is now offline.

## 5. Agentic planner

- Built: `CardRunner`, mailbox planner, `run_bench`, planner timeout. All merged into `agent-harness`; 36 tests pass.
- Sim, one llm-only episode (trial 6, seed 10000): left the desk, no fall, 0.87 m from the goal. It walked in a curve to the left, and turns timed out twice.
- The full benchmark did not finish (card-only stopped at 17 of 50 episodes). There is no card vs LLM comparison yet.
- Hardware (velstand, branch `claude/hw-backend`):
  - Dashboard route: the start check refused (tilt 12.8°, max action 0.83, page command present).
  - ROS route: stood in the air once, then the servo power losses stopped every ground attempt.
- Root cause: the planner can only be as good as the walking and turning underneath it. Neither works on the real duck yet.
- An LLM reply takes far longer than the 30 s default timeout; runs used 300 s.

## Lessons

- Fix power before any policy test. Mixed stiffness from power resets ruined several runs.
- Measure the servos (stiffness, speed limit, delay) and put them in the sim before training.
- Train with random servo stiffness, a joint speed limit and an action-rate penalty.
- Keep one controller and one operator on the robot. Log every run to disk.
- Prove the walking policy on the ground before testing the planner on hardware.

## If the project resumes

- [ ] Fix the battery and power wiring; check voltage under fast motion.
- [ ] Bring the Pi controller and executor code into the repo.
- [ ] Measure servo step responses on a fixed rig (feet clear).
- [ ] Add a servo model to the sim and retrain (with owner OK for the run size).
- [ ] Ground-test standing, then walking, then turning.
- [ ] Run the full planner benchmark in sim, then one real episode.
