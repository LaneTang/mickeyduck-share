# Bench dashboard (servos + sensors)

Web page on the Pi for servo and sensor bring-up.
Open **http://100.71.225.97:8080** (Tailscale only: it binds to the Tailscale IP, not campus Wi-Fi).

## Sections

- **Overview:** each board (servos answering / 5, lowest voltage, hottest servo, error flags), ToF, camera, IMU. Live.
- **HOME position:** Hold all, Release all, Save current pose as HOME (top right; also sets the policy HOME, backs up calibration.json first), Go to HOME (smooth move, then hold). Hold widens a servo's limits if it sits outside them, so it never jumps.
- **Servo check:** live position, voltage, temperature, torque per servo. Wiggle (± steps, then torque off), Hold (torque on where it is), Torque off.
- **Sensors:**
  - ToF (VL53L0X, I²C 0x29): live distance, trace, rate, valid %, mean ± std, min/max, condition. Capture N seconds to CSV.
  - Camera (first `/dev/v4l/by-id/*index0`, 640×480 MJPG): live image, fps, brightness, sharpness with a focus bar, clipped/black %, condition. Snapshot to JPG.
  - IMU (GY-BNO08X, own I²C bus 3 on pins 16 SDA / 18 SCL, 0x4B): gyro, gravity, roll/pitch, condition, gyro trace. Capture to CSV.
  - Captures are saved to `~/servo_dash/captures/` and linked on the page.
- **Calibration** (same flow as LeRobot SO-101 `calibrate()`):
  1. **Set home:** torque off, pose every joint of the board at its zero pose, press the button. Limits reset to 0…4095, then each offset (reg 31) is set so the position reads 2048.
  2. **Start recording:** move each joint by hand to both mechanical ends; min/max are tracked live.
  3. **Stop & save:** min/max go to `calibration.json`, and to the servo angle limits (regs 9/11) if ticked. Joints moved less than 50 steps are skipped.
  - "Reset limits" puts 0…4095 back.
- **Policy test** (`policy_test.py`): run a Pollen ONNX policy (official `velstand.onnx`: 61 in / 14 out, or our fine-tune) on the duck. Layout and joint order come from the ONNX metadata.
  - Put `.onnx` files in `~/mickeyduck/models/` (never commit them: license). Needs `onnx` + `onnxruntime` in `~/tof_venv`.
  - 1. **Joint map:** pose the duck like the HOME picture, Capture HOME, then Nudge each joint (+12° in the policy's + direction) and press OK or Flip. Pictures: `policy_pics/` (from `render_policy_pics.py`, MuJoCo, red = the part that moves).
  - 2. **IMU mount:** capture upright, then nose down 20–40°. Saves `imu_mount.R` (sensor → trunk).
  - 3. **Shadow:** 50 Hz on real inputs, nothing moves. Check gravity ≈ [0, 0, −1] upright and small actions.
  - 4. **Live (in the air first):** torque on, fade-in, clamp to sim range / ±29° of HOME / calibrated ranges, speed cap, command expires 0.5 s after the page goes away, tilt > 45° → torque off, silent servo or stale IMU → stop. Sliders: vx ±0.15, vy ±0.10, wz ±0.6.
  - **Motion sliders** (live, change while running): max speed (default 60°/s), smoothing (low-pass, default 0.2), action size (× policy action, default 1.0), fade-in (default 2 s).
  - **E-STOP** (header, every section): torque off on all servos. Servo-status polling pauses while the policy runs.
  - Saved in `calibration.json`: `policy_map` (per joint id, sign, home_raw) and `imu_mount`.
- **Setup** (collapsed): label a USB board L/R/U, full scan, set ID, set zero for one servo, watch for new ID-1 servos.

## Run

The dashboard runs on the Pi host (not docker), because it needs I²C, the camera and `~/tof_venv`:

```bash
cd ~/servo_dash && (setsid nohup ./run.sh >/dev/null 2>&1 < /dev/null &)
```

`run.sh` restarts the server if it crashes and logs to `~/servo_dash/server.log`. Only one copy runs
(a lock file; a second start says "already running"). Stop it with `~/servo_dash/stop.sh`, never with `pkill`
on the server alone: the loop would start it again within 5 s.

The dashboard reads the IMU. Stop it before any other program (e.g. the duck_core loop) uses the IMU:
two programs on one BNO08x make the chip reset.
It does not start by itself after a reboot.

One-time setup of `~/tof_venv`:

```bash
python3 -m venv ~/tof_venv
~/tof_venv/bin/pip install pyserial adafruit-circuitpython-vl53l0x adafruit-blinka "gpiod>=2.2.2,<3" opencv-python-headless numpy adafruit-circuitpython-bno08x adafruit-extended-bus
```

IMU bus (once, then reboot): `dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=23,i2c_gpio_scl=24,i2c_gpio_delay_us=2` in `/boot/firmware/config.txt`.

## Notes

- Only one program may use a servo port at a time. Stop the dashboard before running other servo tools on the same board.
- Ports: USB boards (`/dev/serial/by-id/*`, jumper on B) and GPIO UARTs `ttyAMA0/2/3` (jumper on A).
- Joint map = `~/mickeyduck/duck_core/joint_map.py` (L 20-24, R 10-14, U 30-34, mouth 34).
- HD-1910 offset (reg 31): reading = raw − offset, sign in bit 15. Writing 128 to reg 40 does nothing on this servo.
- Not yet tested on hardware: Set home for a whole board, range recording, and writing angle limits (regs 9/11) on the HD-1910.
