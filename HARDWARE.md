# MickeyDuck hardware architecture

Recorded: 2026-11-28. Source: the three hardware diagrams supplied by the project owner in chat, plus the owner's current delivery status.

Datasheet follow-up (2026-11-29): see [hardware adaptation review](research/DATASHEET_ADAPTATION.md). USB jumper B is confirmed by Waveshare documentation. The owner proposes reusing the Mickey17 camera; its wrist-camera pipeline requests OpenCV capture at 640×480 / 30 fps, but the exact camera model and Pi 5 compatibility remain unverified. Review the per-board 5 A power constraint before assembly. (The BNO055 was later replaced by a GY-BNO08X; see the I²C wiring below.)

This is the project hardware baseline for the Raspberry Pi 5 port. It records the intended configuration, not a completed electrical or motion validation. Use this architecture when planning software and assembly rather than assuming the upstream replica's mainboard, HAT, or bus IMU arrangement.

## Update 2026-12-10: Pi and batteries off the duck (from the project owner)

Replaces the Dec 6 onboard layout below:

- **Off the duck:** Pi 5 and the LiPos. They sit on the bench; cables run to the duck.
- **On the power support** (new print, CAD part 1 in the trunk): servo boards + GY-BNO08X IMU.
  CAD: `MickeyDuck/output/power-support-waveshare/` (`build.py`, `power_support_waveshare_flat.stl`).
  The print has bosses for **one** Waveshare board (M2.5, 37 × 28 mm) and a wall for the IMU
  (zip-tie slots). The owner plans two boards there: the second board's mount is still open.
- **One more board:** bottom back of the head. Spot not fixed.
- Camera and ToF (VL53L0X, not L8CX) stay on the face.

Sim model with this layout (`build_mjcf.py`, default `offboard` since Dec 10): **0.84 kg** (onboard 1.29 kg,
Pollen 0.82 kg). COM 1.9 mm behind the feet (onboard 7.7 mm). Stands at STAND. The trained
policy used the onboard model, so it needs a check or fine-tune on this one. See `model/README.md`.

## Update 2026-12-06: onboard layout (from the project owner)

Superseded by the Dec 10 update above. Replaced the tethered bench rack below for the robot itself:

- 3 LiPos hang around the duck's body.
- Pi 5 goes in the head.
- Camera and ToF on the face.
- IMU in the body (owner: head or body both fine; body chosen, matches Pollen's policy).
- 3 Waveshare boards on the duck. Exact spot not decided.
- Only the Pi 5 power cable leaves the duck (via a dongle).

Sim model estimate: ~1.29 kg (Pollen's duck 0.82 kg). See `model/README.md`.

## Current status and physical arrangement

- The Raspberry Pi 5 has arrived. Its OS, networking, and SSH setup are reported complete; this session has not connected to it yet.
- The owner reports that all accessories have been purchased and 3D printing is scheduled. Other hardware has not arrived yet.
- The diagrams predate that status update. Their dashed outlines and “in cart / to buy” legends are historical annotations, not the current procurement checklist. Exact delivered models and optional items still need inventory confirmation.
- The illustrated initial setup is a **tethered bench configuration**: the Pi, its PSU, three Waveshare boards, and their batteries sit on an external bench rack. The robot carries its servos, torso IMU, head camera, and beak ToF sensor. Cables connect the rack to the robot.
- An untethered onboard installation, its mounting, mass distribution, and Pi power source are not defined by these diagrams.

## Compute and peripherals

| Component | Intended connection / role |
|---|---|
| Raspberry Pi 5 | Main computer for the planned ROS 2, estimation, task planning, and policy runtime integration |
| USB-C PSU | 5.1 V, 5 A; powers the Pi only |
| microSD | OS, software, and policy storage |
| Waveshare R | Pi USB-A connection to board USB-C; right-leg servo chain |
| Waveshare L | Pi USB-A connection to board USB-C; left-leg servo chain |
| Waveshare U | Pi USB-A connection to board USB-C; neck, head and mouth servo chain |
| USB camera | Fourth Pi USB-A connection; UVC intended, exact model and compatibility unverified; mounted in head |
| GY-BNO08X IMU | Own I²C bus 3 (i2c-gpio), address `0x4B`, INT on GPIO25; mounted in torso |
| VL53L0X ToF | Pi I²C bus 1, address `0x29`; mounted on beak |
| Wireless gamepad | Bluetooth intended; pairing and runtime mapping unverified |
| Active cooler | Optional in diagram; Pi fan header |

USB-A #1–#4 in the diagram are logical assignments, not verified physical port numbering. All four USB-A connections are allocated: three servo boards and one camera. Map servo boards to persistent device identities during bring-up rather than relying on USB enumeration order.

The labels **R/L/U (right leg, left leg, upper body) identify the three board instances**; software finds each board by its USB serial number, not by port. They do not establish distinct Waveshare product models. Each board is drawn with its jumper on **B**; the actual model, jumper function, and compatibility must be checked against the delivered boards before connection.

## Servo groups and IDs

The design contains **15 Feetech HD-1910 servos**, divided into three independent groups of five.

| Group | Board label | Region | Intended servo IDs | Supply |
|---|---|---|---|---|
| Chain 1 | Waveshare R (serial `5B79016651`) | Right leg | 10, 11, 12, 13, 14 | LiPo R |
| Chain 2 | Waveshare L (serial `5B79015390`) | Left leg | 20, 21, 22, 23, 24 | LiPo L |
| Chain 3 | Waveshare U (serial `5B8E115647`) | Neck, head, mouth | 30, 31, 32, 33, 34 | LiPo U |

- IDs 10 and 20: hip yaw, inside the trunk.
- IDs 30–31: neck.
- IDs 32–33: head.
- ID 34: mouth.
- The remaining leg joint names, axes, sign conventions, zero offsets, and policy index mapping are not specified by the drawings and must be recorded during integration.
- Each board connects through a DIY adapter to its group's D / V / G servo bus. The diagram uses blue for data, red for servo supply, and gray for ground. Adapter pinout and connector orientation are not yet verified.

The proposal's control diagram specifies **14 joint observations and 14 joint targets**, while this hardware has 15 actuators including the mouth. The runtime must explicitly define which actuators belong to the locomotion policy and how the remaining actuator is controlled. Do not infer policy order directly from numeric servo IDs.

## Power topology

| Power source | Diagram specification | Intended destination |
|---|---|---|
| USB-C PSU | 5.1 V, 5 A | Pi only |
| LiPo R | 2S, XT60, 2200 mAh | Waveshare R DC+ / DC− and right-leg group |
| LiPo L | 2S, XT60, 2200 mAh | Waveshare L DC+ / DC− and left-leg group |
| LiPo U | 2S, XT60, 2200 mAh | Waveshare U DC+ / DC− and neck/head group |

Each battery feeds its own board only. The drawings do not join battery positive terminals or show a series/parallel battery arrangement. Red battery leads go to DC+; black battery leads go to DC−. Gray is the drawing's color for negative/ground wiring.

USB connections to the Pi also exist, so separate battery packs should not be interpreted as proof of galvanically isolated circuits. Actual USB/servo power interaction, voltage compatibility, current capacity, and power-off behavior remain bring-up checks; they are not established by the diagrams.

## I²C sensor wiring (wired and tested Dec 10)

The IMU and the ToF are on **separate** I²C buses. Physical header pin numbers:

| Sensor | Bus | Address | Power | Data | Other |
|---|---|---|---|---|---|
| GY-BNO08X IMU | 3, `i2c-gpio` overlay | `0x4B` | VCC → pin 17 (3V3), GND → pin 25 | SDA → pin 16 (GPIO23), SCL → pin 18 (GPIO24) | INT → pin 22 (GPIO25) |
| VL53L0X ToF | 1 (Pi hardware I²C) | `0x29` | VIN → pin 1 (3V3), GND → pin 6 | SDA → pin 3, SCL → pin 5 | |

Bus 3 comes from this line in `/boot/firmware/config.txt`:

```
dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=23,i2c_gpio_scl=24,i2c_gpio_delay_us=2
```

The BNO08X speaks SH-2/SHTP, not the BNO055 protocol: use `duck_core/adapters/bno08x`. Only `sensor_node` may open the IMU (see `software-design/ARCHITECTURE.md`). Its mounting direction must match the sim model.

## Consequences for the software port

1. Support three serial servo buses with an explicit bus-to-ID mapping and a consistent timestamped robot state.
2. Verify the proposal's 50 Hz control target across all three buses, including read/write latency and handling of a missing group.
3. Add the BNO08X I²C acquisition path and define how its frame and output format feed the policy and estimator.
4. Add the ToF I²C path and verify camera capture on the chosen USB camera. Define the ToF's task role separately; the proposal's ball EKF is based on camera observations.
5. Record camera-to-head and IMU-to-body transforms. Account for neck/head joint motion when projecting the ball into the body frame.
6. Resolve the 14-policy-joint / 15-servo mapping, including mouth control, before enabling whole-body commands.
7. Validate the tethered configuration first. Any later onboard mounting or power redesign needs its own mechanical, electrical, and control validation.

## Original reference diagrams

Copies of the owner's supplied diagrams. Procurement legends are superseded by the current status above. Dec 11: boards and batteries renamed to R/L/U (right leg, left leg, upper body), sensor labels updated to the GY-BNO08X and VL53L0X, and the peripherals diagram was redrawn for the two I²C buses (source: `assets/hardware/src/pi5-peripherals.svg`).

### Power and servo buses

![Pi power, three servo boards, and separate battery packs](assets/hardware/power-and-servo-buses.png)

### Pi 5 peripherals and sensor wiring

![Pi USB allocation and I²C sensor wiring on two buses](assets/hardware/pi5-peripherals.png)

### Physical arrangement and servo IDs

![Robot servo IDs, sensor locations, and external bench rack](assets/hardware/physical-layout-and-servo-ids.png)
