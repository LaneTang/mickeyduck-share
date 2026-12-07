# Task: walk to an ArUco tag on a desk (first milestone)

Agreed with the user on Dec 7, 2026 (New York time). This is the shared definition for the sim
trial, the primitive executor, and later the real-robot test. Change it here, not in chat.

## Scene

| Item | Value | Source |
| --- | --- | --- |
| Surface | Desk, 150 × 150 cm, flat. Frame: origin at desk centre, x toward the tag, z up. | User |
| Edges | Out of scope: starts are kept far from them. Leaving the desk area still counts as a fail in sim. | User |
| Tag | ArUco `DICT_4X4_50`, **ID 1**, black square **0.2065 m** | User, [config/camera_aruco](../config/camera_aruco/) |
| Tag placement | Upright on the desk (perpendicular), standing on its paper edge, at x = +0.55 m, y = 0, facing −x (toward the desk centre). Assumed white margin below the black square: 3 cm, so the black square spans 0.03–0.2365 m height. | User (upright); margin assumed |
| Camera | 640 × 480, fx 323.98, fy 321.88, cx 336.52, cy 272.77, plumb_bob distortion (~89° × 73° FOV) | [camera_intrinsics.yaml](../config/camera_aruco/camera_intrinsics.yaml) |
| Camera mount | Face, `head_camera` site of `model/mickeyduck/robot_walk.xml`: 0.245 m above the soles at the standing pose, looking level. Placeholder spot. | Model |
| ToF | VL53L8CX-class (label "L8CX"): 8 × 8 zones, 45° × 45°, at the `tof` site on the beak. Exact module to confirm. | HARDWARE.md |
| IMU | BNO055 in the torso (`imu` site) | HARDWARE.md |
| Tether | **Tethered** (bench rack, cables to the robot). Sim models a cable pull on the trunk back toward the rack. Parameters are assumptions until measured (see below). | User |

## Start

- The duck stands still at a random spot and random heading (0–360°):
  x ∈ [−0.55, 0.15] m, y ∈ [−0.45, 0.45] m. So 0.4–1.2 m from the tag, ≥ 0.2 m from every edge.
- The tag may be out of view at the start.

## End (success)

All of these, within **60 s**:

1. Distance from the tag plane to the duck's front (`mouth_tip`) is **0.15–0.25 m** (target 0.20 m).
2. Lateral offset of the trunk from the tag's centre line: **≤ 0.05 m**.
3. Facing the tag: heading error **≤ 15°**.
4. Standing still for **2 s** (trunk speed < 0.03 m/s).
5. The duck **never touched** the tag.

## Fail

Falls (policy termination), touches the tag, leaves the desk area, or 60 s timeout.

## Sensing rule (sim and real)

The executor may use only what the real robot has: head camera images, ToF zones, IMU, joint
encoders (for camera pose through the neck), and its own commands. Simulator ground truth is
used **only to score** a trial, never to steer.

## Known constraints

- Camera height 0.245 m vs tag centre ~0.13 m: at 0.2 m the whole tag is not in view with a
  level head. The executor tilts the head down ~20° with the head-pose command (`look()`).
- The tag must be fully in view to be detected: at ≥ ~0.15 m it fits (vertical FOV 73°).
  Closer than that, use the ToF for distance.
- The walking policy (trial 1) was trained **without a tether**. Tether pull may make it fall.
- Sidestepping is weak (~30 % of command): the executor uses turn + forward only.

## Assumptions to replace with measurements

- Tag white margin under the black square (3 cm).
- Camera = the calibrated `lekiwi_camera` (640 × 480, same focus). Recalibrate if not.
- Camera / ToF / IMU positions on the duck (placeholders in the MJCF).
- Tether: exits the trunk back; rack 0.3 m behind the desk edge on the start side (−x);
  pull 0.1–0.4 N toward the rack plus drag. Measure: exit point, cable mass per metre, route.

## Executor plan (v2, sensors only)

`search()` turn in place until the tag is seen → `approach()` steer by tag bearing, forward speed
by tag distance → `align()` square up in front of the tag → `stop()` stand, hold. Each step has a
timeout; a lost tag goes back to `search()`.
