# Camera + ArUco settings for MickeyDuck

Copied as-is from the user's ROB6003 handoff (Dec 7): `README.txt`, `aruco_config.yaml`,
`camera_intrinsics.yaml`. Source details are in `README.txt`.

## Use in sim (primitive executor trials)

- Tag: ArUco `DICT_4X4_50`, black square **0.2065 m**. Tag ID not decided (course map uses 1, 2, 4, 7, 8).
- Camera: 640 × 480, fx 324.0, fy 321.9, cx 336.5, cy 272.8, plumb_bob distortion.
  Field of view from these: **~89° horizontal, ~73° vertical** (MuJoCo camera `fovy` ≈ 73.4).
- Camera mount on the duck: not in these files. Sim uses the `head_camera` site in
  `model/mickeyduck/robot_walk.xml` (face, placeholder spot).

## Check before trusting

- These settings replace LETS_EXPERIMENT.md's proposed AprilTag 36h11 ~12 cm. Needs team OK.
- The calibration is the course's `lekiwi_camera`. Not confirmed to be the duck's camera.
  Recalibrate (or confirm same camera, 640 × 480, same focus) before real-robot tests.
- `square_size_m: 0.025` in the calibration is the checkerboard, not the tag.

## Decision 2026-12-10

- Owner: same camera as Mickey17; use this file as is on the duck. Dashboard calibration.json "camera" = this file.
- Lens was refocused on Dec 10 (sharpness 7 -> ~470), after this calibration. Re-check is P2 (HANDOFF.md).
- Duck image is upside down (camera mounted 180 deg): rotate the image 180 deg before use;
  for intrinsics that means cx' = 639 - cx, cy' = 479 - cy, p1 and p2 change sign (fx, fy, k1-k3 unchanged).
