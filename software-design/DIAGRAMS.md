# MickeyDuck software diagrams (v1)

Pictures of [ARCHITECTURE.md](ARCHITECTURE.md). If they disagree, ARCHITECTURE.md wins.
Source SVGs are in [diagrams/](diagrams/). Dec 10, 2026.

## 1. Software architecture (owner's design)

Planner → executor → local controller → servo firmware. The sensor node feeds the executor (IMU, joints) and the planner (camera, ToF).

![Software architecture](diagrams/0_architecture.svg)

## 2. System blocks

Three layers: agent, harness (Pi 5), hardware (duck).

![System blocks](diagrams/1_system_blocks.svg)

## 3. Data flow

Slow loop (agent, one turn every 1–3 s) and fast loop (50 Hz control).

![Data flow](diagrams/2_data_flow.svg)

## 4. ROS 2 node graph

Topics, the `/primitive` action and `/estop`. The three fast nodes run in one process.

![Node graph](diagrams/3_node_graph.svg)

## 5. Directory layout

```
~/mickeyduck_ws/src/
├── duck_interfaces/        # Primitive.action, RobotState.msg, ServoRaw.msg
├── duck_sensors/           # sensor_node: BNO08X, camera, ToF, joint state
├── duck_control/           # local_controller: 3 Feetech buses, safety, e-stop
├── duck_executor/          # primitive_executor
│   ├── executor_node.py    # action server, one primitive at a time
│   ├── policy_runtime.py   # 65-input obs builder + ONNX, HOME + 1.0 × action
│   └── primitives/
│       ├── policy/         # stand.py  walk.py  turn.py
│       └── direct/         # look.py  nod.py  home.py  joint.py  relax.py
├── duck_planner/           # agentic_planner (later)
├── duck_teleop/            # keyboard_client (backup for the console)
└── duck_bringup/
    ├── launch/             # demo.launch.py
    └── config/             # joints.yaml, limits.yaml, policy.yaml
models/                     # policy .onnx, never in git
console/  (on the laptop)   # dashboard website
```
