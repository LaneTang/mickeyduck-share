# Per-tick diagnostic trace

`GET /api/policy/trace` returns the most recent run's bounded in-memory trace. Fetch it after stopping or faulting, before starting another run. Export is rejected while running so copying and serializing the full trace cannot contend with policy ticks. It retains 3000 records (about 60 seconds at 50 Hz, less when error events are present), reports dropped records, and clears on a new run. It does not write to disk or stream HTTP inside the control loop.

Record arrays follow metadata `joint_names` / `servo_ids`. Angles are radians, angular rates rad/s. `policy_target_rad` is the model target before blend, clamps and smoothing. `goal_raw` is the integer actually passed to the hardware writer; `goal_rad` is that integer converted back to joint space. `q_rad` and `measured_raw` are the readings taken before inference. A shadow or fault-suppressed write has null goals and `goal_written=false`; do not confuse that with sending zero. Serial writes are not servo acknowledgements.

Tick/read/inference/write timestamps use the process monotonic clock. `imu_sample_wall_s` is the timestamp supplied by the IMU reader, while `imu_read_wall_s` is wall time when the policy consumes it; these are not sensor hardware timestamps and must not be directly subtracted from monotonic time. Fault events preserve the reason, and the third excessive-tilt sample is recorded after torque-off without claiming a goal write. Existing policy limits and control behavior are unchanged.

Fake-hardware test (requires NumPy, no robot connection):

```sh
python3 -m unittest discover -s tools/servo_dash -p 'test_policy_tick_trace.py' -v
```
