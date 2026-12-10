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

## Dec 10: Pi and batteries off the duck

Owner update (HARDWARE.md, Dec 10): Pi 5 and LiPos come off the duck. Boards + IMU go on
the power support; one board at the bottom back of the head. New variant `--payload=offboard`.
**Not the default yet**: `mickeyduck/` is still the onboard build that Trial 1 trained on.

| | Offboard (Dec 10) | Onboard (committed) | Pollen |
| --- | --- | --- | --- |
| Mass | 0.84 kg | 1.29 kg | 0.82 kg |
| COM vs feet center (x) | 1.9 mm behind | 7.7 mm behind | 0 mm |
| Stands 3 s at STAND (stiff) | yes, 2.3° tilt | yes, 2.0° | yes, 0.2° |
| Max joint torque to stand | 0.15 N·m (knee) | 0.17 N·m | 0.07 N·m |

Built and checked on the Mac (scratch copy), Dec 10. Payload spots are estimates.
Next: switch the default to offboard, then check the Trial 1 policy on it / fine-tune.

## Check results (Dec 6)

Default payload = **onboard** (owner's design, HARDWARE.md Dec 6 update).
Build the old bench setup with `--payload=tethered`.

| | Onboard (default) | Tethered | Pollen |
| --- | --- | --- | --- |
| Mass | 1.29 kg | 0.80 kg | 0.82 kg |
| COM vs feet center (x) | 7.7 mm behind | 0 mm | 0 mm |
| Stands 3 s at STAND (stiff actuators) | yes, 2.0° tilt | yes, 2.4° | yes, 0.2° |
| Max joint torque to stand | 0.17 N·m (knee) | 0.15 N·m | 0.07 N·m |

- HD-1910 at 7.4 V: stall 1.47 N·m, rated 0.36 N·m. Standing uses ~11% of stall
  (Pollen's XL330 duck: ~13%). Walking needs more; check in training.
- Feet below trunk origin at STAND: 101 mm (Pollen 117). Trunk origin ~20 mm higher on
  ours; hip-to-foot length about the same. Feet ~5 mm asymmetric (saved CAD pose).
- With the weak actuator values in the MJCF, all models fall. Expected: the training code
  replaces the actuators with its own motor model.

## Masses (Dec 6)

Edit `PAYLOADS` at the top of `build_mjcf.py` when real weights and spots are known.
Payload parts show as orange boxes in the viewer.

- Servos: 21 g each (HD-1910 datasheet, 21 ± 2 g). CAD had 20 g.
- Plastic: CAD hull volume × 350 kg/m³. **A guess.** Weigh the printed parts.
- Removed (original CAD electronics we don't carry, ~27 g as modeled): NP-F970 battery,
  old IMU/hub/pogo PCBs, lens, Pi Zero 2W, robot HAT.
- Onboard adds (estimates):

| Part | Where | g |
| --- | --- | --- |
| 3 × LiPo 2S 2200 mAh | left, right, back of body | 3 × 120 |
| Raspberry Pi 5 + cooler | head center | 65 |
| 3 Waveshare boards | inside body (spot TBD) | 30 |
| Cables | body 50, head 10 | 60 |
| USB camera, ToF | face | 10, 3 |
| BNO055 | body | 3 |

- Battery and Pi spots are guesses. Biggest effects: back battery pulls COM back;
  Pi 5 makes the head heavier (neck servos). Check the Pi 5 fits in the head.

## In training (`microduck_rl` patch)

- Body names now match Pollen's too (`trunk_base`, `yaw2roll`, …, `bottom_head_shell`, `jaw`).
- Motors: Feetech HD-1910, replica baseline: LuwuDynamics 1910 M6 params (Apache-2.0),
  firmware kp 5, 7.4–8.0 V (sag to 7.0 V), 15–30 ms command delay. Includes the replica's
  Feetech goal-limiter fix.
- Printed PLA bearings (14): extra Coulomb friction added to BAM's friction budget,
  random ×0.3–2.5 per episode. Estimate: tau = mu·F·r, mu ≈ 0.3.

| Joints | Bearing | Extra friction (N·m) |
| --- | --- | --- |
| hip yaw/roll/pitch, knee | 16×22×4 | 0.015 |
| ankle | 10×15×3 | 0.010 |
| head yaw, head roll | 16×22×4 | 0.006 |
| mouth | 10×15×3 | 0.003 |
| neck pitch, head pitch | none | 0 |

HD-1910 base friction is ~0.016 N·m, so printed bearings roughly double it on leg joints.

## Still placeholders (TODO)

- [ ] Weigh printed parts and the assembled duck; update `build_mjcf.py`
- [x] HD-1910 motor model: in `microduck_rl` (patch `patches/microduck_rl_29fe1f1_mickeyduck-hd1910.diff`)
- [ ] IMU spot and direction (body; now: old IMU PCB spot)
- [ ] Camera / ToF spot (face; now: old lens spot)
- [ ] Real spots of batteries, Pi 5, boards
- [ ] Joint signs and zeros from calibration
- [x] Task `Mjlab-Velocity-{Flat,Rough}-MickeyDuck-HD1910` builds and steps on Mac CPU
- [ ] Smoke test on Ubuntu GPU (5 iterations)
- [ ] Measure printed-bearing friction (now an estimate)
