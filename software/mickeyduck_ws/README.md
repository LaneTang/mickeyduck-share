# MickeyDuck Jazzy runtime

From the Pi's prepared `duck` container, run the full graph with fake devices.

```sh
source /opt/ros/jazzy/setup.bash
source /runtime/install/setup.bash
ros2 launch duck_bringup demo.launch.py
```

The default `device_mode:=fake` uses three duck_core fake buses, a level IMU, a
labelled camera frame and a 0.50 m range. It runs the real 65-input ONNX policy
at `/ws/models/trial1_model_3399.onnx`. Set `policy_path:=/absolute/path.onnx`
to test another compatible export. Weights stay on the machines.

`local_controller`, `sensor_node` and `primitive_executor` share the fast
container process. Each 20 ms the acquisition thread reads three buses in
parallel, converts their feedback, samples the IMU and passes the newest ROS
messages in memory to the executor. The executor immediately returns its joint
target to the controller. The same typed topics remain available to ROS clients.
Duplicate topic deliveries do not produce a second motor write. Camera and ToF
have their own workers. The controller's watchdog and e-stop continue running
while the executor performs inference. The controller also watches the active
console session. If its 150 ms lease expires during a stalled inference, the
controller slews toward its saved standing target and discards late motion output. The timing log counts overwritten frames,
skipped releases and frames completed after their deadline.

The controller preloads the measured pose before enabling torque and blends into
stand over one second. Joint limits and the slew limit apply immediately before
every write. On target expiry or sustained low voltage it slews to its last safe
standing-policy target (training HOME before the first settled stand). A fall or
loss of required feedback releases torque. E-stop latches until restart. Relax
releases all three boards and waits for acknowledgements. A subsequent explicit
goal can re-arm only with healthy, level feedback.

After a stop ramp reaches zero command, the executor reports `SETTLING` until fresh IMU readings show tilt below 10° and angular speed below 0.20 rad/s for 200 ms. If the body fails to settle within five seconds after the ramp, the primitive returns a timeout. The executor continues the zero-command policy and waits for measured settling before accepting further motion.

## Console and keyboard

Use the [laptop console instructions](console/README.md). The web client and
keyboard client share the loopback SSH tunnel to rosbridge. On the laptop, `uv` can supply the keyboard client dependency.

```sh
uv run src/duck_teleop/duck_teleop/keyboard.py
```

The keyboard accepts typed primitive arguments, `stop`, `!` for e-stop and
`quit`. Its heartbeat originates on the laptop so a lost SSH link expires a goal.

## Physical bring-up

The controller uses the three board serial numbers in `config/joints.yaml`.
Update `duck_bringup/config` with measured model-frame zeros, signs, encoder
travel and IMU mount. Rebuild after editing the source configuration.
During startup the controller reads HD-1910M mode register 33 on every ID. Both
position servo (0) and position PD (4) support position targets. A missing
reply or another mode stops startup before torque enable. The controller then
reads the saved P gain (register 21) and working P gain (register 50). Every working gain must match the verified
raw value for the training policy in `policy.yaml`.
The hardware path refuses incomplete calibration. A level gravity measurement
alone cannot identify the yaw-axis alignment.

For a read-only gain check before all joint calibration is available, use the Pi
host during the board handover. Once the dashboard releases its lock, the command
reads mode (33), saved P (21) and working P (50) for all 15 IDs. Missing readings
appear as `null` and produce a nonzero exit. Check the working values against the
selected policy and installed firmware before recording the verified gain.

```sh
cd ~/mickeyduck_ws
PYTHONPATH=~/mickeyduck ~/tof_venv/bin/python tools/read_servo_gains.py
```

The Pi's existing compose file lives in `~/mickeyduck`. Its hardware overlay is
`~/mickeyduck_ws/docker/hardware.compose.yaml`. Review the resolved mapping with

```sh
cd ~/mickeyduck
docker compose -f compose.yaml -f ../mickeyduck_ws/docker/hardware.compose.yaml config
```

For a supervised hardware session, apply the overlay to the `duck` service. It
builds from the local `mickeyduck:jazzy` base, mounts the workspace at `/runtime`,
maps the USB boards, I²C, GPIO and camera, and shares the bench dashboard's flock.
Build the workspace inside that container with `cd /runtime && colcon build`,
then source the install overlay. With the owner present, the duck supported
in the air, and the dashboard stopped with its `stop.sh`, launch with
`device_mode:=hardware policy_path:=/ws/models/<selected-export>.onnx`.
Hardware startup can enable torque once the required feedback and checks pass.
No boot service is enabled by this workspace.
