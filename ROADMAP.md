# MicroDuck walking demo roadmap

Aligned 2026-12-01 with the team's [MicroDuck Roadmap](references/TEAM_ROADMAP.md).

## First milestone

Let the duck walk from A to B. Focus the first demo on locomotion, then integrate the harness and validate the whole system in simulation before rollout on the actual robot.

Dates below are the roadmap's December targets, interpreted as 2026. Owners are retained as written; unassigned work stays open. Deliverables and validation steps below translate the checklist into proposed completion criteria.

## Software tasks

| Task | Target | Owner in roadmap | Deliverable and current evidence |
| --- | --- | --- | --- |
| CAD the housing | Dec 3 | Unassigned | Housing and mounts for the actual build, with joint clearance and cable routing checked. Existing replica CAD and print assets are reference inputs. |
| Make the URDF | Dec 3 | Claude | Robot description with joint names, axes, limits, collision geometry, mass and inertia matching the planned moving assembly. Preserve the external bench rack configuration in the hardware baseline. |
| Set up Isaac Sim | Dec 5 | Unassigned | Import the robot, check joint/frame conventions, and prepare a reproducible standing and walking scene. The simulator-to-policy adapter must reproduce the audited observation/action contract. |
| Check the provided default policy | Dec 5 | Claude | Existing audit identifies `velstand` as the default walking slot and checks `alpha_walking` as a comparison. Validate the chosen model and deployment configuration in closed-loop simulation; desktop inference alone does not complete this task. |
| Fine-tune walking policy | Unscheduled | Unassigned | Keep this work item; first measure the frozen-policy baseline, then use tracking/stability gaps to scope training for the Feetech build. |
| Roll out walking in simulation | After policy evaluation and any required tuning | Kevin | Record standing, commanded motion, stopping, falls, and A-to-B trials with the selected model and configuration. |
| Implement the harness | After walking simulation in the roadmap sequence | Unassigned | Settle the primitive interface, command ownership, completion feedback, cancellation, and failure handling. API design can proceed while simulation work runs. |
| Roll out the whole system in simulation | After harness integration | Unassigned | Demonstrate A-to-B execution through the harness, including start, completion, stop, and failure paths. |

## Hardware tasks

| Task | Target or dependency | Owner in roadmap | Completion evidence |
| --- | --- | --- | --- |
| Print everything | Dec 3 entry | Unassigned | Original wording is “done Dec 3rd”; as of Dec 1, treat completion as unconfirmed. Check the physical parts against the selected CAD revision and print inventory. |
| Assemble | After parts are ready | Unassigned | Verify joint identity, clearances, wiring, sensor mounts, and tether routing against the hardware baseline. |
| Bring up | After assembly | Unassigned | Establish board identities, servo communication, IMU acquisition, bounded commands, and measured power/timing margins. |
| Calibrate | After bring-up | Laien | Save measured joint zeros, directions and limits, plus the IMU mounting/frame convention. |
| Roll out on the actual robot | After simulation rollout and hardware calibration | Unassigned | Progress through supported standing and limited walking to the A-to-B trial using the validated configuration. |

Mechanical work and simulation preparation can proceed in parallel. Hardware rollout depends on the whole-system simulation result and completed bring-up/calibration.

## Decisions to settle

1. Define the first demo's behavior checklist. Proposed minimum: stand, walk, stop; add turning if the selected A-to-B route requires it. Keep other behaviors on the backlog until the team selects them.
2. Choose the public walking call: time, speed, distance, or a combination. The existing actor accepts `vx`, `vy`, and `yaw_rate`; duration belongs in the executor. Distance and A-to-B completion require a defined position/progress estimate and feedback rule.
3. Set the A-to-B distance, endpoint tolerance, surface, allowed tether/support conditions, timeout, and repeat count before scoring trials. No numerical acceptance thresholds have been agreed in the supplied roadmap.
4. Assign the open owners and dates, including fine-tuning and harness integration.

## Integration baseline

- Preserve the audited 61-value observation and 14-action contract. Explicitly map the three Feetech buses to policy joints; mouth servo 34 remains outside locomotion control.
- Model the actual moving mass, sensor frames, actuator behavior and tether effects. The Pi, boards and batteries are currently planned on an external bench rack.
- Validate the 50 Hz read–infer–write target and stale-state behavior on the Pi. Validate each board's published 5 A constraint against measured chain loads before loaded walking.
- Use the existing default-policy audit to avoid repeating artifact inspection. Isaac Sim setup and closed-loop locomotion remain separate deliverables.

## Supporting project records

- [Hardware baseline](HARDWARE.md)
- [Pretrained policy and Feetech audit](research/PRETRAINED_POLICY_AND_FEETECH.md)
- [Datasheet adaptation and bring-up details](research/DATASHEET_ADAPTATION.md)
- [Replica CAD reference](https://github.com/fanhao375/microduck-replica-cad)

The roadmap sets project priorities. The November research records retain their original evidence dates and supply the technical details for each work item.
