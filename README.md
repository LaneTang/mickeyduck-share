<h1><img src="project-website/img/icon-240.png" alt="" width="48" align="top"> MickeyDuck</h1>

A 15-servo duck robot that walks with a learned policy, wrapped in an agentic harness that turns one request into stages: search, approach, align, done.
ROB-GY 6003 Foundations of Robotics final project, NYU Tandon, Fall 2026.

**[Project website](https://lanetang.github.io/mickeyduck-share/)** ·
[Slides](https://lanetang.github.io/mickeyduck-share/files/MickeyDuck-final-presentation.pptx) ·
[Robot video](https://lanetang.github.io/mickeyduck-share/#videos) ·
[Assembly assistant](https://mickeyduck-assembly.vercel.app/)

[![MickeyDuck title card with the real robot stepping on a table](project-website/img/og.jpg)](https://lanetang.github.io/mickeyduck-share/)

## Results at a glance

| | Result |
|---|---|
| Falls under pushes (sim) | 80% fewer after fine-tuning on our robot model |
| Turning at 0.5 rad/s (sim) | 78% of the command, vs 36% for the pretrained policy |
| Walk-to-tag (sim) | 18 of 20 runs succeeded (executor v7, older policy, fixed layouts) |
| Servo tracking (real) | About 3× lower error at gain P32 than P5 |
| Real robot | The policy steps on hardware; no real walk-to-tag success yet |

Full numbers, limits and caveats are on the [website](https://lanetang.github.io/mickeyduck-share/#limits).

## How it works

- **Planner** picks one primitive per turn from the tag pose (ArUco) and ToF range.
- **Primitive executor** builds the policy observation, runs the RL walking policy at 50 Hz and sends joint targets.
- **Local controller** owns the servos and enforces travel limits, rate limits, tilt checks and e-stop.
- **Hardware:** Raspberry Pi 5 and three 2S LiPos on a tethered bench rack; three Waveshare servo boards (R/L/U), 15 HD-1910 servos, GY-BNO08X IMU, USB camera and VL53L0X on the duck.

Training uses Pollen Robotics' [microduck_rl](https://github.com/pollen-robotics/microduck_rl) (mjlab / MuJoCo). It lives next to this repo, not inside it.

## Repository map

| Path | What is there |
|---|---|
| [project-website/](project-website/) | Project website source, deployed to GitHub Pages |
| [software/mickeyduck_ws/](software/mickeyduck_ws/) | ROS 2 workspace: sensors, executor, control, console, agent channel |
| [executor/](executor/) | Agent harness: card runner, sim backend, ROS primitive client, benchmark |
| [cards/](cards/) | Task cards (desk ArUco, hardware demos) |
| [model/](model/) | MuJoCo model builder and checks |
| [software-design/](software-design/) | Architecture (source of truth) and diagrams |
| [HARDWARE.md](HARDWARE.md) | Parts, wiring, power and servo IDs |
| [BENCH_BRINGUP.md](BENCH_BRINGUP.md), [CHECKLIST.md](CHECKLIST.md) | Bench bring-up and print/build checklists |
| [to Print/](to%20Print/), [datasheets/](datasheets/), [references/](references/REPLICA_BOM.md) | Printable parts, datasheets, BOM and purchase links |
| [research/](research/), [INTERIM_SUMMARY.md](INTERIM_SUMMARY.md) | Fine-tuning notes and lessons learned |
| [tools/](tools/) | Servo bench and dashboard, ToF test, agent channel client |
| [agent-logs/](agent-logs/) | Daily work logs from the people and agents on the project |

## Team

**Laien Tang**, hardware lead: hardware selection, printing, assembly, troubleshooting.
**Kevin Lam**, software lead: simulation, policy training, agent planner.
Contribution split is on the [website](https://lanetang.github.io/mickeyduck-share/#team).

## Printable parts and attribution

The STL files are single-copy models; required quantities are in the [checklist](CHECKLIST.md). Original MicroDuck geometry derives from Pollen Robotics and the replica CAD by 机械行者Robo, hosted by [fanhao375/microduck-replica-cad](https://github.com/fanhao375/microduck-replica-cad), source commit `2dd453f467af0469afb10a042f3cc02accc59bf3`. Those original models and derivatives retain [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) attribution, noncommercial and share-alike terms.

IDs 32–34 are separately generated experimental two-ring plain-bearing models, not ball bearings or validated replacements. Each STL contains two rings for one assembly. Print one assembly first and check fit, retention and free movement before making the full quantity. Metal ball bearings remain the intended final solution.

Manufacturer datasheets retain their respective publishers' ownership. Project adaptation notes describe the planned configuration and do not establish completed hardware validation.
