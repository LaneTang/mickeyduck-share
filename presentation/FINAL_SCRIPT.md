# Final presentation: script draft

ROB-GY-6003 · Fri Dec 11, 2026 · **10 min max** · 3 speakers, about 3:15 each.
Slides = short cues only. Say the script, don't read the slides.

Speakers: **A** = ___ · **B** = ___ · **C** = ___ (fill in names)

Every number below comes from our logs. **[FILL]** = needs today's real-robot result.

| # | Slide | Who | Time |
|---|---|---|---|
| 1 | Title | A | 0:15 |
| 2 | Motivation | A | 0:45 |
| 3 | Problem + frames | A | 1:00 |
| 4 | Data | A | 0:45 |
| 5 | Prior work | B | 0:45 |
| 6 | System block diagram | B | 1:00 |
| 7 | Training | B | 0:45 |
| 8 | Metrics (equations) | B | 0:30 |
| 9 | Result: robustness | C | 0:45 |
| 10 | Result: turning | C | 0:40 |
| 11 | Result: walk-to-tag (sim) | C | 0:40 |
| 12 | Real robot / demo | C | 1:00 |
| 13 | Conclusions | A | 0:30 |
| 14 | References | none | 0:00 |
| | **Total** | | **9:20** + 40 s spare |

---

## 1. Title (A, 0:15)

**Slide:** "MickeyDuck: a small duck robot that walks to where you tell it" · photo of the duck · names.

> Hi, we're ___. Our project is MickeyDuck, a small duck robot. You give it a task in plain words, and it walks there.

## 2. Motivation (A, 0:45)

**Slide:** three icons: waiter · soccer shot · duck → tag. One line: "Real tasks have stages."

> Real tasks have stages. A waiter picks up, carries, then serves. A soccer shot is approach, line up, kick.
> Today's robot policies, whether VLA, imitation or RL, are conditioned on one command. They do one stage well.
> But a policy doesn't know which stage it's in, when a stage is done, or how to recover when one fails. That part is usually left outside the policy.
> That's our problem. Our test case is a small duck that has to walk to a tag.

## 3. Problem definition + frames (A, 1:00)

**Slide:** left: frame diagram, world W, body B (x forward, y left, z up), camera C on the head, tag T. Right: stage strip SEARCH → APPROACH → ALIGN → DONE, with "planner picks" above the arrows and "policy runs" below.

- **Given:** task in words · policy π(a | o, c) with c = (vx, vy, wz, head) in B · sensors: IMU, joints, camera, ToF
- **Find:** stages k = 1..K, each with command c_k and a stop condition
- **Done:** tag in T, gap ≈ 0.20 m, small side error, no fall

> Given: a task in plain words, and a walking policy conditioned on a command: forward speed, side speed, turn rate in the body frame, plus head targets. It reads the IMU and joints at 50 Hz and outputs 15 joint targets.
> Find: the sequence of stages, the command for each stage, and when each stage ends.
> The planner works from the camera. It sees the tag in the camera frame and moves it to the body frame. The policy only ever sees the body frame.
> Done means stopping about 20 cm in front of the tag, facing it, without touching it and without falling.

## 4. Data (A, 0:45)

**Slide:** sim screenshot (64 ducks) · CAD render · one calibration number.

> Our data is mostly simulation. We train in MuJoCo with 64 ducks in parallel, with random pushes, delays and battery voltage.
> The model comes from our CAD: masses, joints, and a servo model of the HD-1910.
> Real data: we calibrated all 15 joints on the robot. Zero, direction and travel range were checked against the dashboard.

## 5. Prior work (B, 0:45)

**Slide:** three logos/boxes: Harness VLA [1] · Pollen MicroDuck [2] · PPO [3].

> We build on three things.
> From our lit review, Harness VLA [1] keeps a learned model frozen and wraps it in a harness of primitives and an agent. We do the same, but our learned part is a walking policy, not a VLA.
> Pollen Robotics released the MicroDuck and its training code [2]. We fine-tune their walking policy with PPO [3].
> Compared to class: there, the controller is model-based and we design the estimator by hand. Here, the policy learns the controller end to end from IMU and joints. A classic layer still sits around it: safety limits, a rate limiter, and the tag geometry.

## 6. System block diagram (B, 1:00)

**Slide:** the block diagram (sensors → executor → controller → servos; camera/ToF → planner).

> Here is the whole system on a Raspberry Pi 5, in ROS 2.
> Sensors in: IMU and joint encoders at 50 Hz go to the primitive executor. Camera and the ToF distance sensor go to the planner.
> The planner picks one primitive per turn. The executor runs it. For walking, it feeds the policy and sends joint targets.
> The local controller owns the servos. It enforces travel limits and rate limits, and does e-stop. Safety never depends on the planner.

## 7. Training (B, 0:45)

**Slide:** reward curve, or "3400 iterations · 2 h 52 min · RTX 3070".

> We didn't train from scratch. We started from Pollen's pretrained policy and fine-tuned it on our own duck model: our masses and our HD-1910 servos.
> The first run took 3400 iterations, about 3 hours on a laptop GPU. When we moved the Pi and batteries off the duck, we fine-tuned again on the lighter model.

## 8. Metrics (B, 0:30)

**Slide:** three equations only.

- Fall rate: falls per run, counted when tilt > 45°
- Velocity tracking: e_v = (1/N) Σ_k ‖v_cmd,k − v_k‖
- Task success: S = N_success / N_trials, plus lateral error |y_T| at the stop
- Stage errors: share of failures caused by a wrong stage switch

> We judge it three ways: how often it falls, how well it follows a speed command, and how often it finishes the task.

## 9. Result: robustness (C, 0:45)

**Slide:** ONE bar chart. Falls under hard pushes, 64 ducks × 20 s. Pollen 74 · ours iter 1500: 52 · ours iter 3000: **15**.

> Hard test: pushes every half second, head swinging ±170°. Pollen's policy fell 74 times on our duck. After fine-tuning, 15.
> Honest note: on a bigger 256-duck rerun, iterations 3000 and 3399 were within noise of each other. Training had plateaued.

## 10. Result: turning (C, 0:40)

**Slide:** ONE chart. Achieved / commanded, ours vs Pollen: turn 0.5 rad/s: 78% vs 36% · walk+turn: 84% vs 59% · backward: 65% vs 26% · sideways: 30% vs 0%.

> We also measured how much of the command it actually follows. Turning in place at 0.5 rad/s doubled. Backward walking more than doubled. Sideways is still weak, so the planner turns first and then walks forward.

## 11. Result: walk-to-tag in sim (C, 0:40)

**Slide:** sim video (head-cam inset) + "18 / 20 · 0.8 cm".

> The full task in simulation: random start on a 1.5 m desk. The executor searches, approaches, aligns.
> Our best version succeeded 18 of 20 times, stopping with 0.8 cm average side error. Both failures were stage switches: it called DONE while the body still drifted, and it kept APPROACH on an old tag estimate. In sim, a hand-written state machine picked the stages. Today the planner does.

## 12. Real robot / demo (C, 1:00)

**Slide:** live demo, or video. **[FILL]**

> On the real robot: all 15 joints calibrated, servo gains matched to training, and the full ROS 2 stack tested on the Pi.
> **[FILL: what the hardware run showed today, e.g. stand time, walk distance at 0.15 m/s, falls.]**
> What we learned in sim before hardware: at 0.20 m/s our safety rate limiter made the duck tip past 45°. So the demo runs at 0.15 m/s.

## 13. Conclusions (A, 0:30)

**Slide:** 3 short lines.

1. Fine-tuning on our own model: 5× fewer falls under pushes, and turning at 0.5 rad/s doubled.
2. Policy + harness: the agent plans, the policy balances, safety sits underneath.
3. Sim-to-real is the hard part: servo gains and safety filters change the behavior.

> Thank you. Questions?

## 14. References (IEEE)

[1] Y. Zhang, H. Zhang, *et al.*, "Harness VLA: Steering frozen VLAs into reliable manipulation primitives via memory-guided agents," arXiv:2607.08448, 2026.
[2] Pollen Robotics, "microduck_rl," GitHub repository, 2026. [Online]. Available: https://github.com/pollen-robotics/microduck_rl
[3] J. Schulman, F. Wolski, P. Dhariwal, A. Radford, and O. Klimov, "Proximal policy optimization algorithms," arXiv:1707.06347, 2017.
[4] E. Todorov, T. Erez, and Y. Tassa, "MuJoCo: A physics engine for model-based control," in *Proc. IEEE/RSJ IROS*, 2012, pp. 5026–5033.
[5] S. Garrido-Jurado, R. Muñoz-Salinas, F. J. Madrid-Cuevas, and M. J. Marín-Jiménez, "Automatic generation and detection of highly reliable fiducial markers under occlusion," *Pattern Recognit.*, vol. 47, no. 6, pp. 2280–2292, 2014.

---

## Open items before class

- [ ] Names for A / B / C
- [ ] Real-robot result or video for slide 12
- [ ] Sim video for slide 11 (on the GPU laptop: `~/Projects/MickeyDuck/videos/`)
- [ ] Rehearse with a timer: under 10 min
