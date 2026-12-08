# Bench bring-up (before assembly)

Everything laid flat on the desk, nothing in the body. Tick each box. Tool: [tools/servo_bench.py](tools/servo_bench.py).

## 0. Before any power
- [ ] Beep test each board: D, V, G don't short to each other
- [ ] Each servo's pin 1 beeps to D
- [ ] Battery pigtail: red to +, black to −. Check against the board label
- [ ] Jumper on B (USB) on all 3 boards
- [ ] Batteries charged (2S full is 8.4 V)

## 1. Pi alone
- [ ] Pi boots on its own 5 V 5 A USB-C supply (never from a LiPo)
- [ ] `sudo raspi-config` → Interface → I2C on, then reboot
- [ ] `pip install pyserial`, copy `tools/servo_bench.py` to the Pi

## 2. Sensors (Pi pins 1 3V3, 3 SDA, 5 SCL, 6 GND)
- [ ] `i2cdetect -y 1` shows `28` (BNO055) and `29` (ToF)
- [ ] Camera: `v4l2-ctl --list-devices` lists it; grab one frame

## 3. One servo
New servos are all ID 1. Two ID-1 servos on one bus = garbage. Add servos to the bus one at a time; each newcomer is the only ID 1, so `setid 1 <new>` is safe.
- [ ] Board on USB, 1 servo plugged, battery on
- [ ] `ls /dev/ttyACM*` shows the board
- [ ] `scan` → `[1]`
- [ ] `read 1` → voltage ≈ battery voltage
- [ ] `setid 1 <new>`, write the ID on tape on the servo
- [ ] Repeat for all 15: 10–14 right leg, 20–24 left leg, 30–34 head

## 4. Full chains
- [ ] Each board: plug its 5 servos, `scan` shows all 5
- [ ] `wiggle <id>` each servo (±9°, horn free)
- [ ] Servo gets warm or `scan` drops IDs → unplug, check wiring
- [ ] All 3 boards + camera on the Pi at once: `ls /dev/ttyACM*` shows 3
- [ ] Note each board's serial: `ls -l /dev/serial/by-id/`

## 5. Record
- [ ] Which board serial is right leg / left leg / head
- [ ] Any servo that failed, and why
