# Laptop console

Build the local bundle with Node 22 or newer.

```sh
cd software/mickeyduck_ws/console
npm ci
npm run build
python3 -m http.server 8000 --bind 127.0.0.1
```

In the Pi Jazzy environment, source the workspace overlay and run
`ros2 launch duck_bringup console_bridge.launch.xml`. The bridge listens on loopback.
On the laptop, forward the port and open [the console](http://127.0.0.1:8000).

```sh
ssh -N -L 127.0.0.1:9090:127.0.0.1:9090 mickey@100.71.225.97
```

For an **isolated fake-feedback graph**, the policy executor starts with
`ros2 run duck_executor primitive_executor --ros-args -p policy_path:=/path/to/trial1.onnx`.
The Pi image supplies duck_core via `PYTHONPATH=/ws:$PYTHONPATH`. The executor
requires current `/imu` (body-frame orientation and gyro) and `/joint_states`
before it accepts a policy goal. It publishes desired positions to `/joint_targets`.

Each browser connection gets its own session ID. The executor issues a challenge
every 20 ms and expires a session 150 ms after issuing its last answered challenge.
An expired goal ramps toward the stand command on the next 20 ms tick. A new
motion requires a fresh goal. The stop button cancels the current goal. E-stop
calls the local controller's `/estop` service and displays its reply.

This checkpoint implements walk, turn and stand in the executor. The hardware
controller, sensor node and remaining primitives are pending.
