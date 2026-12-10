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

The full Pi graph starts with `ros2 launch duck_bringup demo.launch.py`; it starts
the bridge itself. Run the standalone bridge only when connecting an existing
graph that lacks one. Default demo mode uses fake devices and the Trial 1 ONNX.

Each browser connection gets its own session ID. The executor issues a challenge
every 20 ms and expires a session 150 ms after issuing its last answered challenge.
An expired goal ramps toward the stand command on the next 20 ms tick. A new
motion requires a fresh goal. The stop button cancels the current goal. E-stop
calls the local controller's `/estop` service and displays its reply.

The console offers all eight v1 primitives, operator stop and e-stop, a task
publisher, camera, ToF, robot state and the call/result timeline. A stale goal
may be rejected after a connection interruption. Submit a new goal when the
Pi confirms the heartbeat. Robot state displays the controller's latched faults.
