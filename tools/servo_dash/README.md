# Servo dashboard

Web page on the Pi to scan servo buses, set IDs, wiggle, zero and record calibration.
Open **http://100.71.225.97:8080** (Tailscale only; it binds to the Tailscale IP, not campus Wi-Fi).

Start / restart on the Pi (files in `~/servo_dash`):

```bash
docker rm -f servo_dash; docker run -d --name servo_dash --network host --user 1000:1000 --group-add 20 -v /dev:/dev --device-cgroup-rule="c 166:* rmw" --device-cgroup-rule="c 204:* rmw" -v ~/servo_dash:/app -w /app mickeyduck:jazzy python3 server.py --host 100.71.225.97 --port 8080
```

- Ports: USB boards (`/dev/serial/by-id/*`, jumper on B) and GPIO UARTs `ttyAMA0/2/3` (jumper on A).
- Joint map = `~/mickeyduck/duck_core/joint_map.py` (L 20-24, R 10-14, U 30-33 + mouth 29, mouth ID still open).
- Wiggle refuses near the 0/4095 seam; "Set zero here" writes 128 to reg 40 (current position -> 2048, saved in EEPROM).
- Calibration is saved to `~/servo_dash/calibration.json` (zero time, sign, min, max per servo ID).
