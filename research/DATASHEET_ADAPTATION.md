# Datasheet-based hardware adaptation

Planning alignment (2026-12-01): use the [walking demo roadmap](../ROADMAP.md) for milestone order and ownership. The implementation order below describes hardware adaptation dependencies; it can proceed alongside CAD/URDF and simulation preparation. Actual-robot walking follows simulation validation and hardware calibration.

Checked 2026-11-29 against the four files in the School Drive datasheets folder, manufacturer documentation, the pretrained-policy audit, and the Mickey17 repository. No hardware was connected or configured.

## Decision

The interfaces are suitable for implementing the pretrained policy contract. Retain the 61-value observation / 14-action interface and start with frozen weights. This establishes interface feasibility, not dynamic compatibility: gain response, latency, loaded supply voltage, calibration, and balance still need measurements.

## Sources

- [HD-1910-C001 / HD1910M specification, A/0, 2026-09-07](https://drive.google.com/file/d/14N3mSiHzaEAQDBASuHy6WSCeGcJPqsH2/view): printed pages 2–4 and 7; local copy in `output/pdf/`.
- [Waveshare specifications/FAQ reference export](https://drive.google.com/file/d/1itMD6BgjO2uYa6EWlkpkibDVwjXkWADI/view): a reformatted reference, not a manufacturer-issued standalone datasheet. Cross-checked with the [official product page](https://docs.waveshare.com/Bus_Servo_Adapter_A), [FAQ](https://docs.waveshare.com/Bus_Servo_Adapter_A/FAQ), and [USB wiring instructions](https://docs.waveshare.com/Bus_Servo_Adapter_A/Product-Wiring-Example).
- [Waveshare official schematic](https://drive.google.com/file/d/1WDJgl7-zLiYpn8Y87Bth5Qv6y-Y3D4RT/view): visually inspected; local copy in `output/pdf/`.
- [BNO055 datasheet](https://drive.google.com/file/d/18_TGBEF-hJ2GLhWip9hcck0IOCngDhCX/view): revision 1.8, sections 3.3–3.7 and 4.6; manufacturer PDF downloaded to `tmp/pdfs/bno055.pdf` for page inspection.
- [Mickey17 pipeline](https://github.com/LaneTang/mickey17-imitation-learning/blob/2609ec9245e7f12fdc2c8e9a577976c80800fedb/pipeline_cmd.md), plus `deployment/preflight.py` and `docs/ROBOT_SETUP.md` at that revision.

## Feetech servos

Confirmed by the product specification:

- Half-duplex TTL serial, 8N1, factory 1 Mbps and ID 1.
- 4096 counts per revolution, nominal center 2048; 12-bit magnetic encoder.
- Mode 4 is pure position PD for Sim2Real and is listed as factory default. Read back actual delivered firmware/mode; a default is not a measurement.
- Feedback includes position, speed, voltage, load, current, and temperature.
- Working supply 4–8.4 V. At 7.4 V the table lists 0.9 A rated current and 2 A stall current per servo; at 6 V, 0.69 A and 1.6 A respectively.
- Overtemperature shutdown is listed as enabled; overcurrent and voltage protection are listed as disabled by default. Their configurable thresholds must be reviewed, not assumed active.

Required software work:

1. Use Feetech packet handling and the matching HD1910 register map, not Dynamixel startup writes. The product specification alone does not define packet checksums, all register addresses, speed scaling, or gain-to-physical-unit conversion; the matching protocol/memory manual and readback remain necessary.
2. Store measured zero, sign, and limits per joint. Position conversion is conceptually `q_model = sign * (raw - zero_raw) * 2*pi/4096`, with an explicitly defined model-zero convention and wrap handling. Home-relative observations subtract the policy home pose afterward.
3. Map policy slots to names and then buses: left IDs 20–24, neck/head 30–33, right 10–14. Mouth 34 is separate. Confirm installed identity physically.
4. Measure modest step responses and tune/model gains, limits, profiling, friction, backlash, and delay. XL330 P/D values cannot be copied numerically. Never equate ONNX stiffness metadata with servo registers.

## Waveshare boards and power

These are three instances of Bus Servo Adapter (A), not three different A/B/C product models. USB uses jumper position B. The CH343 converts USB serial; the board does not execute neural inference or a high-level motor policy. Verify driver binding and use stable `/dev/serial/by-id` names if unique; otherwise bind by physical USB path.

The schematic shows a common ground and a shared `DC_IN0` net feeding both servo connectors. They are the same servo bus, not independent power/control channels. It also contains onboard 5 V / 3.3 V logic supplies; the FAQ's “no regulation” refers to the servo output rail, not an absence of all regulators. The servo rail is not regulated to a safer voltage. Retain the separate Pi PSU.

The manufacturer FAQ specifies **5 A maximum per board**. The schematic contains a `MAX:6A` connector annotation, which does not supersede the published 5 A board limit. Five servos at the 7.4 V rated-current values sum to 4.5 A; five simultaneous stalls sum to 10 A (8 A at the 6 V stall values). These are bounding arithmetic, not measured gait current. Three batteries do not eliminate each board's limit.

Before full-load walking, measure each chain's peaks, sustained current, and voltage sag; establish limits or redesign distribution for the actual load. If separate suitably rated power injection is needed, design it explicitly: the existing V connections join the power rail, so do not simply parallel an extra supply.

Implement three bus workers with one coherent observation builder. Measure read/infer/write time and cross-bus sample skew at 50 Hz (20 ms period), define missing-device and stale-state handling, and record per-chain voltage because the three packs can discharge differently.

## BNO055 on Pi 5

The device can provide the gyro and fused orientation needed to form the pretrained policy's six inertial inputs. The actor does not need nine extra IMU fields appended to its input.

Candidate initialization: verify chip identity, enter CONFIGMODE, set units and mounting convention, restore appropriate calibration, then enter normal-power IMU fusion mode. The datasheet specifies 19 ms for operating-mode to CONFIGMODE and 7 ms back; initialization/reset has separate longer startup waits. IMU mode uses accelerometer plus gyro and supplies fusion at 100 Hz; it avoids magnetic heading dependence near motors, but yaw can drift and this is a design recommendation, not an on-robot validation. Evaluate NDOF only if magnetic heading is required and calibrated in the actual assembly.

Adapter requirements:

- Configure BNO055 to **0x28** when sharing the bus with the intended ToF at 0x29. The chip datasheet selects 0x28 with COM3 low and 0x29 with COM3 high; actual breakout straps must be inspected. Do not assume the board's address from the chip default.
- Verify breakout supply, interface selection, pull-ups and 3.3 V logic. The chip datasheet cannot establish an unidentified breakout's VIN behavior.
- Decode signed little-endian gyro consistently with UNIT_SEL: raw/16 gives deg/s, then multiply by pi/180; rad/s selection uses raw/900. If a library returns SI values already, do not scale again.
- Quaternion components use raw/16384. Establish component order, rotation direction, and sensor-to-trunk mounting. Derive projected gravity with upright output `[0,0,-1]` and unit norm. Alternatively normalize a validated gravity-vector output; do not pass its m/s² magnitude or specific-force sign directly into the actor.
- Use burst reads where supported: datasheet section 3.7 explains LSB/MSB consistency. Timestamp reads, poll independently of inference, and reject failed/stale samples. Multiple blocks are not automatically simultaneous just because each word is coherent.
- Confirm rotation/tilt signs in static and controlled-motion checks before enabling the policy. Fusion has limitations under sustained acceleration/vibration; test under foot impacts.
- BNO055 uses I²C clock stretching. Test the actual Pi 5 controller, kernel, library, cables and shared ToF traffic under load. Do not apply old-Pi clock-slowdown advice indiscriminately. UART is a possible fallback if supported by the delivered breakout, with a separate interface/pin configuration.

## Mickey17 camera reuse

The owner proposes reusing the Mickey17 camera. The repository identifies a wrist-mounted camera captured through OpenCV at requested 640x480 and 30 fps via `/dev/video0`; it does not establish an exact manufacturer/model or guarantee UVC/Pi 5 compatibility. A second base camera is also mentioned as unused, so “the wrist camera” is the current candidate rather than a confirmed hardware identification.

Bring-up: identify the physical camera and USB VID/PID, enumerate V4L2 formats, verify an actual sustained frame rate and frame age, use a stable device path, and calibrate intrinsics/distortion after fixing resolution/focus. Calibrate camera-to-head and head-to-body transforms using time-aligned neck/head angles. Manage exposure, motion blur and stale frames independently of the 50 Hz motor loop. The old Mickey17 capture settings are a starting request, not calibration or measured Pi performance.

The camera serves the multimodal agent and general target-grounding tools, not the pretrained proprioceptive walking actor. RGB plus a separate ToF is not automatically a registered RGB-D camera.

## Implementation order

1. Pi-only: pin ONNX model/configuration, reproduce observation/action assembly and run inference timing checks.
2. BNO055-only: validate address, units, gravity, mounting, calibration, timestamps, and sustained acquisition with the intended ToF traffic when available.
3. One servo: packet/readback checks, zero/sign calibration, modest response measurements; then expand to each chain.
4. Integrated acquisition: demonstrate full-loop timing, current/voltage margins, and fault handling before loaded motion.
5. Frozen-policy simulation with the measured Feetech model, then supported standing and incremental walking. Retrain/fine-tune only where measurements show a remaining gap.

No register gains, limits, driver installations, wiring changes or robot commands were applied during this review.

## Manual supplement added 2026-11-29

The Drive supplement includes fresh, unmodified Markdown bodies retrieved from Feetech's electronic-manual backend: SCS protocol v1.0 and STS register manual v1.1. These are official electronic text snapshots, not manufacturer-issued PDFs. The downloaded API metadata records later revisions than the replica repository's September snapshots. The generic STS memory table must be read together with the HD-1910-C001 product specification and actual firmware readback; generic operating-mode defaults must not override the HD1910-specific mode-4 specification.

Official Raspberry Pi configuration/GPIO references and Adafruit's BNO055 integration guide are indexed separately. Adafruit's wiring examples describe its own breakout, and its legacy Raspberry Pi clock-stretching workarounds do not establish a requirement for Pi 5. The camera manufacturer/model remains unconfirmed; no camera datasheet is claimed.
