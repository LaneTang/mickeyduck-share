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
