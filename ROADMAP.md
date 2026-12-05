## what we need to get

1st presentable demo / milestone : let the duck walk from A to B

### Todo(software)

1. ⁠CAD the housing (Dec 3rd)
2. ⁠make the urdf (just claude, Dec 3rd)
3. ⁠setup simulation env on issac sim (Dec 5th)
4. ⁠check what is the default policy provided already (claude, Dec 5th)
5. ⁠fine-tune walk policy ()
6. rollout on simulation ( in charge of Kevin )
7. implement the entire harness stuff ()
8. rollout on the whole sys simulation ()

### Todo(hardware)

~~1. print everything out (Dec 3rd)~~
2. ⁠assemble ( Dec 5th, doing)
    1. trim the printed
    2. assemble( doing )
    3. reprint if needed
        ~~1. the head( where put the ToF and Cam ) need to re-cad~~
        2. solder the ToF with it's pins ( Makerspace's soldering iron sucks, **pending now**)
        ~~3. get ready for the bearing stl file to print tmr.~~
        ~~4. print bearing~~
        ~~5. get ready for repint stuff~~
        5. sand polish by sand to the pieces
3. bring-up
4. calibration ( in charge of Laien )
5. (after rollout on simulation)rollout on actual robot

## Need to discuss / consider?

1. what behaviors(policy primitives) we want, make a checklist
2. the function: call what? -> walk(time?, speed?, distance?)