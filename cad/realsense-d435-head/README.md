# RealSense D435 on the duck's face (2026-12-14)

Replaces the USB camera + VL53L0X ToF with one Intel RealSense D435 (RGB + depth).
Only the face part changes. The head shells stay as printed.

Datasheet: [RealSense_D400_Series_Datasheet_337029-017_Mar-2026.pdf](../../datasheets/RealSense_D400_Series_Datasheet_337029-017_Mar-2026.pdf)
(D435 drawing: Figure 10-9, p. 139. Size: Table 3-52, p. 67.)

## v5 pocket face (recommended): `18_face_part_D435_v5_pocket.stl`

One part, no spacer. The back half of the camera (12.5 mm) sits in a pocket on the face; the front half shows.
Screws go in from inside the head, through the pocket floor.

- The pocket follows the camera's taper: back about 84.5 × 20 mm, 90 × 25 at the front (taper measured from the
  datasheet drawing, ±0.5 mm). It has 0.3 mm clearance per side, so the camera centres itself.
- Camera centre is 8 mm lower than the old lens (y = 32 in the face frame). This is the deepest spot that clears the hood:
  the camera back is 11.4 mm in front of the face, and its front is 36.5 mm in front of the face.
- The pocket can't go inside the head. The head opening is the D-shaped face outline: 87.7 mm wide only at the very
  bottom, ~72 mm higher up. The camera is 84.5–90 mm wide.
- Gaps to the head shells (assembly model): part 1.3 mm, camera 4.1 mm.
- Removed: the 4 Pi-Zero posts on the back (the Pi is off the duck since Dec 10), the old camera posts, the ToF holder
  and its openings.
- Screws: 2 × **M3 × 14** socket head from the back. Each hole has a Ø6 × 1.2 mm counterbore, so a screw goes
  **2.5 mm** into the camera (max 3).

Print: back face on the bed, pocket opening up. Use supports **only under the cup's floor ledge**. The ledge overhangs
the neck by up to ~8 mm, on the side that faces the hood, so it doesn't show. (I tried a flared neck to avoid supports:
it hits the hood at every position.) PLA, 4 walls, 20 % infill. The part is ~30 cm³ (about 35 g solid PLA, ~15 g at 20 %).

Before printing:
- [ ] Caliper your camera's **back** face (width, height). If it isn't about 84.5 × 20, change `BACK_W`/`BACK_H`
      in `build_v5_pocket.py` and re-run.
- [ ] Optional: print only the top 5 mm of the cup as a fit ring and check that the camera slides in.
- [ ] Check that the USB-C plug clears the cup. On the drawing, the port is on one end, in the front (exposed) half.

Rebuild (needs the assembly GLB from the outer `MickeyDuck/output/replica-assembly/`):

```
uv run --with trimesh --with numpy --with scipy --with manifold3d --with shapely \
       --with networkx --with rtree --with matplotlib python build_v5_pocket.py
```

Writes the STL, `assembly_preview_v5_pocket.stl`, `validation_v5.json` (incl. the search table).

---

# Older option: v4 flat face + 12.2 mm spacer

## Parts to print

| File | What | Print |
| --- | --- | --- |
| `18_face_part_D435_v4.stl` | new face plate | flat front face on the bed, like the old face. PLA, 4 walls |
| `18b_D435_spacer_12.2mm.stl` | 12.2 mm spacer between face and camera | big face on the bed, holes vertical |

`assembly_preview_face_spacer_D435.stl` is for viewing only (face + spacer + a 90 × 25 × 25 camera box). Don't print it.

## Why it looks like this

- The D435 is 90 × 25 × 25 mm and 75 g. The head is only 91.8 mm wide, so the camera can't go inside it.
- The top shell has a hood that sticks out ~10.7 mm past the face. Its opening (87.7 mm) is narrower than the camera.
  So the camera sits in front of the hood, on a 12.2 mm spacer (about 1.5 mm clearance).
- The spacer is a separate part. If it were moulded onto the face, the face would need support under the whole plate.

## Face plate v4 vs the original 18_face_part

- Removed: 4 Pi-camera posts, the ToF holder and its window lip.
- Filled: the lens opening and the ToF window.
- Added: a 4 mm stiffening pad on the back, between the 4 posts, and 2 × Ø3.4 holes 45 mm apart (the D435's M3 pattern),
  centred on the old lens centre.
- Unchanged (checked by volume difference = 0): outline, flat front face, and the 4 tall posts (Pi Zero 58 × 22.5 pattern).

## Assembly

1. With the head open, put the spacer on the face front and the D435 on the spacer: glass facing forward,
   the Intel logo side against the spacer.
2. From inside the head: 2 × **M3 × 20** socket head through the face pad, face and spacer into the camera.
   Grip is 17.5 mm, so a screw goes **2.5 mm** into the camera. The datasheet maximum is 3 mm, so don't use longer screws.
   The datasheet torque is 0.4 N·m: snug, not tight.
3. Put the face into the shells as before.
4. The USB-C port is on one end of the camera. Use a right-angle USB-C → USB-A **3.x** cable, run it back along the
   head and down the neck, and plug it into a blue USB 3 port on the Pi 5.

## Fit check in the head (assembly model, not a print)

The parts were placed in the head assembly `MickeyDuck/output/replica-assembly/mickeyduck-ft-v2.2.glb` (outside this repo) (ICP fit to the
original face, error < 0.01 mm). Gaps from the D435 box: top shell **3.1 mm**, bottom shell 10.5 mm, beak top
13.5 mm, jaw 41 mm. The spacer stays 5.2 mm inside the face outline. The assembly model is a layout check,
not exact CAD, so measure the real head (below). Picture: `preview_in_head.png`.

## Check before printing

- [ ] Caliper the printed head: the distance from the face front to the hood's front edge. The model says ~10.7 mm.
      If yours is more than 10.7 mm, raise `STANDOFF` in `build.py` and change `SCREW_L` by the same amount, then re-run.
      The script refuses insertions outside 1.5–3 mm.
- [ ] Your camera: check that its back holes are 45 mm apart.

## Effects on the robot (v4 and v5, not tested)

- Mass: +75 g camera, +~6 g spacer; minus the old camera, ToF and eye. The head gets ~65 g heavier and its mass
  moves forward ~25 mm. The robot goes from ~0.84 kg to ~0.90 kg. The walking policy was trained without this:
  update `model/build_mjcf.py` and re-check STAND before walking.
- Neck/head servos (HD-1910, rated ~3 kg·cm): the camera adds ~0.6 kg·cm at the head pitch joint. Should be OK. Watch the temperatures.
- Power: up to 3.4 W (~0.7 A at 5 V) from the Pi's USB (datasheet Table 7-8). The Pi 5 needs its 5 A supply.
- Depth needs ≥ 17.5 cm at 640×480, or ≥ 10.5 cm at 424×240 (datasheet Table 4-12). Closer objects get no depth.
- FOV: depth 87° × 58° (16:9), RGB 69° × 42°. The sim camera (`config/camera_aruco/`) is the old USB camera.
  It needs the D435's intrinsics and its new position (~37 mm further forward).
- The ToF is gone: its I²C bus 1 and the USB port the old camera used are now free.

## Rebuild

```
uv run --with trimesh --with numpy --with scipy --with manifold3d --with shapely \
       --with networkx --with rtree --with matplotlib python build.py
```

The run writes the STLs and `validation.json`.
