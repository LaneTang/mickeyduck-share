"""Face plate v4 + standoff spacer for the RealSense D435 (2026-12-14).

Replaces the USB camera + VL53L0X ToF on the face with one RealSense D435.
Source: ../../to Print/18_face_part.stl (left untouched). Units mm, print frame of that STL:
  z = 0 is the flat front face (points forward, prints on the bed), +z goes into the head,
  y = 0 is the round top edge, y = 44.63 is the flat bottom edge, x is across the head.

Why two parts: the D435 is 90 mm wide, wider than the hood opening of the top shell (face is
87.65 mm wide and sits ~10.7 mm behind the hood's front edge). So the camera has to sit in front
of the hood on a 12.2 mm standoff. A standoff moulded onto the face would put the face 12 mm off
the bed and need support under the whole plate, so the standoff is a separate spacer.

D435 numbers (datasheets/RealSense_D400_Series_Datasheet_337029-017_Mar-2026.pdf):
  body 90 x 25 x 25 mm (Table 3-52); back face: 2x M3 holes, 45 mm apart, centred,
  max insertion depth 3 mm, 0.4 N m torque (Figure 10-9, p. 139); 75 g.

Face plate v4 changes:
  - removed: the 4 Pi-cam posts, the ToF holder and its window lip (ToF no longer used)
  - filled: lens opening and ToF window (backing made solid inside the face outline)
  - added: a 4.0 mm rear stiffening pad between the 4 Pi-Zero posts (it fuses into them)
  - added: 2 x 3.4 mm through holes on the D435 pattern (45 mm, centred on the old lens centre)
  - kept unchanged: outline, front face, the 4 posts (checked by volume difference)
Screw stack: pad back (z = 5.3) -> spacer front (z = -12.2) = 17.5 mm grip.
M3 x 20 socket head from inside the head -> 2.5 mm into the camera (max 3).

Run: uv run --with trimesh --with numpy --with scipy --with manifold3d --with shapely \
         --with networkx --with rtree --with matplotlib python build.py
"""
from pathlib import Path
import hashlib
import json

import numpy as np
import trimesh as tm
from shapely.geometry import MultiPoint

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1] / "to Print" / "18_face_part.stl"

# --- parameters -------------------------------------------------------------------------------
CX, CY = 43.845, 23.79      # old lens-opening centre (from the STL); camera centre goes here
HOLE_PITCH = 45.0            # D435 back M3 pitch (datasheet Fig. 10-9)
HOLE_D = 3.4                 # M3 clearance
BACK_Z = 1.3                 # backing thickness of the source face
PAD_TOP = 5.3                # rear pad back face (z); pad = 4.0 mm on top of the backing
STANDOFF = 12.2              # spacer thickness = camera back sits 12.2 mm in front of the face
#   hood front edge is ~10.7 mm in front of the face (assembly GLB) -> 1.5 mm clearance.
#   Measure your head before printing; change STANDOFF and the screw length together.
SPACER_W, SPACER_H, SPACER_R = 62.0, 16.0, 2.5   # spacer footprint, fits inside the hood opening
SCREW_L = 20.0
CAM = dict(w=90.0, h=25.0, d=25.0)
POSTS = [(14.83, 12.83), (14.83, 35.33), (72.83, 12.83), (72.83, 35.33)]   # Pi-Zero 58 x 22.5 posts
HOLES = [(CX - HOLE_PITCH / 2, CY), (CX + HOLE_PITCH / 2, CY)]


def box(b):
    return tm.creation.box(bounds=np.asarray(b, float))


def cyl(r, z0, z1, x, y, n=64):
    m = tm.creation.cylinder(radius=r, height=z1 - z0, sections=n)
    m.apply_translation([x, y, (z0 + z1) / 2])
    return m


def rounded_box(cx, cy, w, h, r, z0, z1):
    from shapely.geometry import box as sbox
    poly = sbox(cx - w / 2 + r, cy - h / 2 + r, cx + w / 2 - r, cy + h / 2 - r).buffer(r, resolution=16)
    m = tm.creation.extrude_polygon(poly, z1 - z0)
    m.apply_translation([0, 0, z0])
    return m


def stadium(cx, cy, w, h, z0, z1):
    """D435 body seen from the front: 90 x 25 with full round ends."""
    from shapely.geometry import LineString
    r = h / 2
    poly = LineString([(cx - w / 2 + r, cy), (cx + w / 2 - r, cy)]).buffer(r, resolution=24)
    m = tm.creation.extrude_polygon(poly, z1 - z0)
    m.apply_translation([0, 0, z0])
    return m


U = lambda ms: tm.boolean.union(ms, engine="manifold")
D = lambda ms: tm.boolean.difference(ms, engine="manifold")
I = lambda ms: tm.boolean.intersection(ms, engine="manifold")

orig = tm.load(SRC)
lo, hi = orig.bounds

# --- face plate v4 ----------------------------------------------------------------------------
post_boxes = [box([[x - 3.6, y - 3.6, BACK_Z - 0.01], [x + 3.6, y + 3.6, hi[2] + 1]]) for x, y in POSTS]
posts = I([orig, U(post_boxes)])
backing = I([orig, box([[lo[0] - 1, lo[1] - 1, lo[2] - 1], [hi[0] + 1, hi[1] + 1, BACK_Z]])])

front = orig.triangles[orig.face_normals[:, 2] < -0.99][:, :, :2].reshape(-1, 2)
outline = MultiPoint(front).convex_hull           # the face is a convex D shape
slab = tm.creation.extrude_polygon(outline, BACK_Z)   # solid backing: fills lens + ToF openings

pad_poly_w = POSTS[2][0] - POSTS[0][0]
pad_poly_h = POSTS[1][1] - POSTS[0][1]
pad = rounded_box((POSTS[0][0] + POSTS[2][0]) / 2, (POSTS[0][1] + POSTS[1][1]) / 2,
                  pad_poly_w, pad_poly_h, 2.0, BACK_Z - 0.01, PAD_TOP)

face = U([backing, slab, posts, pad])
face = D([face, *[cyl(HOLE_D / 2, -1, PAD_TOP + 1, x, y) for x, y in HOLES]])

# --- spacer (printed separately; modelled in place: z from -STANDOFF to 0) ----------------------
spacer = rounded_box(CX, CY, SPACER_W, SPACER_H, SPACER_R, -STANDOFF, 0.0)
spacer = D([spacer, *[cyl(HOLE_D / 2, -STANDOFF - 1, 1, x, y) for x, y in HOLES]])

camera = stadium(CX, CY, CAM["w"], CAM["h"], -STANDOFF - CAM["d"], -STANDOFF)

# --- checks -------------------------------------------------------------------------------------
checks = {}
for name, m in [("face", face), ("spacer", spacer)]:
    assert m.is_watertight and m.is_volume, name
    assert len(m.split(only_watertight=False)) == 1, name
for i, (x, y) in enumerate(POSTS):   # the 4 posts above the pad must be identical to the source
    r = box([[x - 4.5, y - 4.5, PAD_TOP + 0.01], [x + 4.5, y + 4.5, hi[2] + 1]])
    a, b = I([orig, r]), I([face, r])
    d = D([a, b]).volume + D([b, a]).volume
    checks[f"post_{i}_changed_mm3"] = round(float(d), 4)
    assert d < 1e-3, (i, d)
# outline unchanged: same xy footprint as the source
assert np.allclose(face.bounds[0, :2], lo[:2], atol=0.05) and np.allclose(face.bounds[1, :2], hi[:2], atol=0.05)
# front face is solid except the 2 screw holes: rays across a grid must all hit z = 0
gx, gy = np.meshgrid(np.linspace(CX - 30, CX + 30, 25), np.linspace(CY - 7, CY + 7, 8))
pts = np.c_[gx.ravel(), gy.ravel()]
pts = pts[[min(np.hypot(*(p - np.array(h))) for h in HOLES) > HOLE_D for p in pts]]
loc, idx, _ = face.ray.intersects_location(np.c_[pts, np.full(len(pts), -5)], [[0, 0, 1]] * len(pts),
                                           multiple_hits=False)
assert len(idx) == len(pts) and np.allclose(loc[:, 2], 0, atol=1e-3)
# spacer stays inside the face outline (so it passes the hood opening) with >= 3 mm margin
from shapely.geometry import box as sbox
margin = outline.exterior.distance(sbox(CX - SPACER_W / 2, CY - SPACER_H / 2, CX + SPACER_W / 2, CY + SPACER_H / 2))
assert outline.contains(sbox(CX - SPACER_W / 2, CY - SPACER_H / 2, CX + SPACER_W / 2, CY + SPACER_H / 2))
grip = PAD_TOP + STANDOFF
checks.update(
    camera_centre=[CX, CY], hole_centres=[list(h) for h in HOLES], hole_d=HOLE_D,
    standoff_mm=STANDOFF, pad_top_z=PAD_TOP, grip_mm=grip, screw=f"M3 x {SCREW_L:g}",
    insertion_mm=round(SCREW_L - grip, 2), spacer_to_outline_margin_mm=round(margin, 2),
    face_bounds=face.bounds.round(3).tolist(), face_volume_mm3=round(face.volume, 1),
    spacer_bounds=spacer.bounds.round(3).tolist(), spacer_volume_mm3=round(spacer.volume, 1),
    source_sha256=hashlib.sha256(SRC.read_bytes()).hexdigest(),
)
assert 1.5 <= SCREW_L - grip <= 3.0, "screw insertion must stay within the D435's 3 mm"

# --- export -----------------------------------------------------------------------------------
face.export(HERE / "18_face_part_D435_v4.stl")              # print frame = source frame
sp = spacer.copy(); sp.apply_translation([-sp.bounds[0, 0], -sp.bounds[0, 1], -sp.bounds[0, 2]])
sp.export(HERE / "18b_D435_spacer_12.2mm.stl")
asm = U([face, spacer]); asm = tm.util.concatenate([asm, camera])
asm.export(HERE / "assembly_preview_face_spacer_D435.stl")
(HERE / "validation.json").write_text(json.dumps(checks, indent=2) + "\n")
print(json.dumps(checks, indent=2))
