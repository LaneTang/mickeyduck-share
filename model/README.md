# MickeyDuck sim model (MJCF)

Our duck for MuJoCo / `microduck_rl`. Built on the Mac from our CAD URDF.

**Status: v0, CAD only. Not ready to train on.**

## Files

- `mickeyduck/robot_walk.xml`: the robot. Generated, don't edit by hand.
- `mickeyduck/scene_walk.xml`: robot + floor.
- `mickeyduck/assets/`: collision hulls (one per CAD part), also used as visuals.
- `mickeyduck/build_report.json`, `check_report.json`: build and check results.
- `build_mjcf.py`: URDF → MJCF. `check_model.py`: compare with Pollen's model.
- `upstream/`: copies of Pollen's `joints_properties.xml` and `sensors.xml`.

## Rebuild (Mac)

```sh
cd model
uv venv --python 3.11 .venv && uv pip install --python .venv/bin/python mujoco numpy
.venv/bin/python build_mjcf.py <output/urdf-export/mickeyduck_description> <microduck_rl/.../microduck/robot_walk.xml>
.venv/bin/python check_model.py <microduck_rl/.../microduck/robot_walk.xml>
```

The URDF source folder is only on the Mac (`MickeyDuck/output/urdf-export/`).

## Matches Pollen

- Joint names and order (15, policy order). Body `trunk_base`.
  Sites `imu`, `left_foot`, `right_foot`, `mouth_tip`, `tof`, `head_camera`.
  Geoms `left_foot_collision`, `right_foot_collision`. Only soles touch the floor.
- Joint axes within ~2° of Pollen's. 6 flipped to match + direction.
- Zero pose and leg lengths about the same, so Pollen's STAND pose fits.

## Check results (Dec 6)

| | Ours | Pollen |
| --- | --- | --- |
| Mass | 0.797 kg (estimate, tethered) | 0.821 kg |
| Feet below trunk origin at STAND | 101 mm | 117 mm |
| Feet left / right of center | +36 / −41 mm | ±42 mm |
| Stands 3 s at STAND (stiff actuators) | yes, 2.4° tilt | yes, 0.2° tilt |
| COM ahead of feet center | 0 mm | 0.1 mm |

- Trunk origin sits ~20 mm higher on ours. Hip-to-foot length is about the same (116 vs 112 mm).
- Feet are not symmetric (~5 mm). The saved CAD pose is a bit off. Check on the real robot.
- With the weak actuator values in the MJCF, both models fall. That's expected: the training
  code replaces the actuators with its own motor model.

## Masses (Dec 6, tethered)

Setup = tethered (HARDWARE.md): Pi, PSU, 3 servo boards, 3 LiPos stay on the bench rack.
Edit the table at the top of `build_mjcf.py` when real weights are known.

- Servos: 21 g each (HD-1910 datasheet, 21 ± 2 g). CAD had 20 g.
- Plastic: CAD hull volume × 350 kg/m³. **Biggest guess.** Weigh the printed parts.
- Removed (original CAD electronics we don't carry, ~27 g as modeled): NP-F970 battery,
  old IMU/hub/pogo PCBs, lens, Pi Zero 2W, robot HAT.
- Added: BNO055 3 g (trunk), cables 20 g (trunk), USB camera 10 g (head), ToF 3 g (head).
- Not modeled: pull from the tether cables.
- If we ever go untethered: +~450 g (3 × 2S 2200 mAh ≈ 360 g, Pi 5 + cooler ≈ 65 g,
  boards ≈ 30 g). Would need a new layout and a check that the servos can carry it.

## Still placeholders (TODO)

- [ ] Weigh printed parts and the assembled duck; update `build_mjcf.py`
- [ ] HD-1910 motor model (Pollen's is XL330). Reference: replica's HD-1910 BAM settings
- [ ] IMU spot and direction (now: old IMU PCB spot)
- [ ] Camera / ToF spot (now: old lens spot)
- [ ] Joint signs and zeros from calibration
- [ ] Load it in `microduck_rl` on Ubuntu (task config change, not done)
