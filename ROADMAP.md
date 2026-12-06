## what we need to get

1st presentable demo / milestone : let the duck walk from A to B

### Timeline change (Dec 6)

- Teammate is off campus today. Parts and some hardware are late.
- Hardware: assembly + bring-up moves to **Mon Dec 7**.
- Software does not wait for hardware. Train on the upstream duck model first, swap in our model later.
- Goal: first training run started by **Mon Dec 7 night**.

| Day | Software | Hardware | Presentation |
| --- | --- | --- | --- |
| Sun Dec 6 | sim runs, default policy walks in sim | prep only: trim, sand, solder ToF | remote teammate: draft script |
| Mon Dec 7 | start training run | assemble + bring-up | finish script + slides, rehearse |
| Tue Dec 8 | check training | calibration starts after class | **present** |
| Wed Dec 9+ | rollout in sim, our own model | calibration, tethered tests | — |

### Todo(software)

1. ⁠CAD the housing (Dec 3rd, **failed**, not blocking training now)
2. ⁠make the urdf (Dec 3rd, **failed**, not blocking training now; our MJCF later)
3. ⁠setup sim env (Dec 6)
    1. use `microduck_rl` (mjlab / MuJoCo) + upstream MJCF, not Isaac Sim
    2. ~~confirm we have a CUDA GPU for training~~ (GPU ready, Dec 6)
4. ⁠check the default policy (Dec 6): run `velstand` in sim, does it walk?
5. ⁠fine-tune walk policy
    1. Start training Policy (**Dec 7**, was Dec 6)
    2. swap in our own MJCF once masses and joint map are known
6. rollout on simulation ( in charge of Kevin, Dec 9+ )
7. implement the entire harness stuff ()
8. rollout on the whole sys simulation ()

### Todo(hardware)

~~1. print everything out (Dec 3rd)~~
2. ⁠assemble ( Dec 5th, **doing**, moved to Mon Dec 7, parts late)
    1. trim the printed
    2. assemble( doing )
    3. reprint if needed
        ~~1. the head( where put the ToF and Cam ) need to re-cad~~
        2. solder the ToF with it's pins ( Makerspace's soldering iron sucks, **pending now**)
        ~~3. get ready for the bearing stl file to print tmr.~~
        ~~4. print bearing~~
        ~~5. get ready for repint stuff~~
        5. sand polish by sand to the pieces
3. bring-up (Mon Dec 7)
4. calibration ( in charge of Laien, Dec 8 after class )
5. (after rollout on simulation)rollout on actual robot

### Todo(lit review presentation)

~~1. PPT skeleton for Harness VLA paper (claude, Dec 6th)~~
2. write the speech script ( draft Dec 6 remote, final Dec 7, slides = prompts only, don't read them )
3. make the new PPT from the script ( Dec 7 )
4. rehearse with a timer, under 4 min, everyone speaks equally ( Dec 7 night )
5. present in class ( Dec 8th, check the whiteboard signup )

## Need to discuss / consider?

1. what behaviors(policy primitives) we want, make a checklist
2. the function: call what? -> walk(time?, speed?, distance?)
3. final demo date? needed to set the dates after Dec 9
~~4. do we have a CUDA GPU for training?~~ yes, ready (Dec 6)