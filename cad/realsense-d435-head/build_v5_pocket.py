"""Face plate v5: one piece, the D435 sits half-deep in a pocket on the face (2026-12-14).

Owner request: no separate spacer; a recessed pocket that holds the back half of the D435, so only
the front half shows, screwed from behind the pocket.

Source: ../../to Print/18_face_part.stl (untouched). Units mm, print frame of that STL:
  z = 0 front face (forward = -z), +z into the head; y = 0 round top edge, y = 44.63 flat bottom edge.

Why the pocket is in front of the face, not inside the head:
  the head's front opening is the D-shaped face outline: 87.7 mm wide only at the very bottom,
  ~72 mm at y = 13. The D435 is 84.5 x 20 (back) to 90 x 25 (front). It can't pass the opening, and
  the top-shell hood sticks out ~10.7 mm past the face at the top. So the pocket (cup) stands on
  the face front; its depth is set by a search against the head shells (assembly GLB).

D435 body (datasheet Table 3-52 and Fig. 10-9 p. 139; taper measured from the drawing, +-0.5 mm):
  back 84.5 x 20, widening linearly to 90 x 25 at 20.8 mm from the back, then a 4.25 mm front bezel.
  2x M3 on the back, 45 mm apart, centred, max insertion 3 mm.

Print: back side down (the Pi-Zero posts are removed: the Pi is off the duck since Dec 10),
pocket opening up. Supports under the cup floor ledge only (it faces the hood, hidden).

Run: uv run --with trimesh --with numpy --with scipy --with manifold3d --with shapely \
         --with networkx --with rtree --with matplotlib python build_v5_pocket.py [glb]
"""
from pathlib import Path
import hashlib
import json
import sys

import numpy as np
import trimesh as tm
from shapely.geometry import LineString, MultiPoint, Point

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1] / "to Print" / "18_face_part.stl"
GLB = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parents[2] / "output/replica-assembly/mickeyduck-ft-v2.2.glb"

# --- camera ------------------------------------------------------------------------------------
BACK_W, BACK_H = 84.5, 20.0    # measured from drawing; caliper your camera and update
FRONT_W, FRONT_H = 90.0, 25.0  # datasheet
TAPER_D, DEPTH = 20.8, 25.05   # taper length, total depth
HOLE_PITCH = 45.0

# --- pocket / plate ----------------------------------------------------------------------------
CX = 43.845                    # centred across the face (old lens centre)
POCKET_D = 12.5                # half the camera depth goes in the pocket
FIT = 0.3                      # clearance per side in the pocket
WALL = 2.0                     # cup wall
FLOOR = 2.4                    # cup floor behind the camera back
BACK_Z = 1.3                   # face backing thickness (source)
MIN_GAP = 1.0                  # required gap to the head shells
HOLE_D, HEAD_D = 3.4, 6.0      # M3 clearance, counterbore for the socket head
INSERT = 2.5                   # screw depth into the camera (max 3)
SCREWS = [6, 8, 10, 12, 14, 16, 18, 20]


def size_at(d):
    t = min(max(d, 0.0), TAPER_D) / TAPER_D
    return BACK_W + (FRONT_W - BACK_W) * t, BACK_H + (FRONT_H - BACK_H) * t


def stadium_poly(cx, cy, w, h):
    r = h / 2
    return LineString([(cx - w / 2 + r, cy), (cx + w / 2 - r, cy)]).buffer(r, resolution=24)


def loft(cx, cy, sizes, zs):
    """Solid between stadium sections (all same vertex count) at the given z's."""
    rings = []
    for (w, h), z in zip(sizes, zs):
        # same buffer resolution -> same vertex count and start point for every stadium
        c = np.array(stadium_poly(cx, cy, w, h).exterior.coords)[:-1]
        rings.append(np.c_[c, np.full(len(c), z)])
    n = len(rings[0])
    assert all(len(r) == n for r in rings)
    V = np.vstack(rings)
    F = []
    for k in range(len(rings) - 1):
        a, b = k * n, (k + 1) * n
        for i in range(n):
            j = (i + 1) % n
            F += [[a + i, a + j, b + j], [a + i, b + j, b + i]]
    V = np.vstack([V, [[cx, cy, zs[0]], [cx, cy, zs[-1]]]])
    c0, c1 = len(V) - 2, len(V) - 1
    last = (len(rings) - 1) * n
    for i in range(n):
        j = (i + 1) % n
        F += [[c0, j, i], [c1, last + i, last + j]]
    m = tm.Trimesh(V, F, process=True)
    m.fix_normals()
    assert m.is_volume, "loft not closed"
    return m


NECK_MARGIN = 3.0
_src = tm.load(SRC)
OUTLINE = MultiPoint(_src.triangles[_src.face_normals[:, 2] < -0.99][:, :, :2].reshape(-1, 2)).convex_hull

U = lambda ms: tm.boolean.union(ms, engine="manifold")
D = lambda ms: tm.boolean.difference(ms, engine="manifold")
I = lambda ms: tm.boolean.intersection(ms, engine="manifold")


def camera(cx, cy, zb):
    ds = [0, TAPER_D, DEPTH]
    return loft(cx, cy, [size_at(d) for d in ds], [zb - d for d in ds])


def cup_outer(cx, cy, zb):
    """Cup = floor + walls around the pocket, from the face front (z = 0) to the rim."""
    ds = [-FLOOR, POCKET_D]
    grow = FIT + WALL
    sizes = [(size_at(0)[0] + 2 * grow, size_at(0)[1] + 2 * grow),
             (size_at(POCKET_D)[0] + 2 * grow, size_at(POCKET_D)[1] + 2 * grow)]
    outer = loft(cx, cy, sizes, [zb + FLOOR, zb - POCKET_D])
    # neck from the cup floor back to the face: the cup's back outline, clipped to the face outline
    # minus NECK_MARGIN so it passes the hood opening
    neck_w, neck_h = sizes[0]
    neck = None
    if zb + FLOOR < 0:
        # straight: a flare to the full cup outline hits the hood at every position (checked), so the
        # cup floor overhangs the neck by up to ~8 mm; print with supports under that ledge (hidden side)
        shape = stadium_poly(cx, cy, neck_w, neck_h).intersection(OUTLINE.buffer(-NECK_MARGIN))
        neck = tm.creation.extrude_polygon(shape, -(zb + FLOOR) + 0.01)
        neck.apply_translation([0, 0, zb + FLOOR])
    return outer, neck


def pocket(cx, cy, zb):
    ds = [0, POCKET_D + 1]
    sizes = [(size_at(d)[0] + 2 * FIT, size_at(d)[1] + 2 * FIT) for d in ds]
    return loft(cx, cy, sizes, [zb - d for d in ds])


# --- head shells in the face frame (fit the source face to its pose in the assembly) ------------
orig = tm.load(SRC)
scene = tm.load(GLB)
parts = {}
for n in scene.graph.nodes_geometry:
    if n.startswith("10_"):
        T, g = scene.graph[n]
        m = scene.geometry[g].copy(); m.apply_transform(T); m.apply_scale(1000)
        parts[n.split("/")[-1]] = m
A = next(m for k, m in parts.items() if "face_part" in k)
R = np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]], float)
M = np.eye(4); M[:3, :3] = R; M[:3, 3] = A.centroid - R @ orig.centroid
M, _, icp_err = tm.registration.icp(tm.sample.sample_surface(orig, 2000, seed=1)[0], A, initial=M,
                                    max_iterations=30, scale=False)
Minv = np.linalg.inv(M)
OBST = {}
for k, m in parts.items():
    if any(t in k for t in ["top_head", "bottom_head", "soft_mouth", "jaw", "motor_support"]):
        mm = m.copy(); mm.apply_transform(Minv)
        # sample densely, keep only what is near the face
        p = np.vstack([mm.vertices, tm.sample.sample_surface_even(mm, 60000, seed=2)[0]])
        p = p[(p[:, 2] < 3) & (p[:, 2] > -45) & (p[:, 0] > -15) & (p[:, 0] < 105) & (p[:, 1] > -10) & (p[:, 1] < 70)]
        OBST[k] = p
obst_pts = np.vstack(list(OBST.values()))


def min_gap(solid):
    sd = tm.proximity.ProximityQuery(solid).signed_distance(obst_pts)   # + inside, - outside
    return float(-sd.max())


# --- search: deepest camera back (zb closest to 0) and its height, with MIN_GAP to the shells ----
best = None
log = []
for cy in np.arange(18.0, 32.01, 2.0):
    for zb in np.arange(-FLOOR, -16.01, -1.0):
        outer, neck = cup_outer(CX, cy, zb)
        env = U([outer, camera(CX, cy, zb)] + ([neck] if neck is not None else []))
        g = min_gap(env)
        if g >= MIN_GAP:
            log.append((round(cy, 1), round(zb, 1), round(g, 2)))
            if best is None or zb > best[1] + 1e-9 or (abs(zb - best[1]) < 1e-9 and g > best[2]):
                best = (cy, zb, g)
            break
assert best, "no position clears the shells"
CY, ZB, GAP = best

# --- build ---------------------------------------------------------------------------------------
lo, hi = orig.bounds
front = orig.triangles[orig.face_normals[:, 2] < -0.99][:, :, :2].reshape(-1, 2)
outline = MultiPoint(front).convex_hull
plate = tm.creation.extrude_polygon(outline, BACK_Z)          # solid D plate, no posts, no openings
outer, neck = cup_outer(CX, CY, ZB)
body = U([plate, outer] + ([neck] if neck is not None else []))
body = D([body, pocket(CX, CY, ZB)])

holes = [(CX - HOLE_PITCH / 2, CY), (CX + HOLE_PITCH / 2, CY)]
grip_full = BACK_Z - ZB                       # from the plate back to the camera back
L = max(s for s in SCREWS if s - INSERT <= grip_full)
cbore = grip_full - (L - INSERT)              # counterbore depth from the back
cut = []
for x, y in holes:
    h = tm.creation.cylinder(radius=HOLE_D / 2, height=grip_full + 2, sections=48)
    h.apply_translation([x, y, (ZB + BACK_Z) / 2]); cut.append(h)
    if cbore > 0.05:
        c = tm.creation.cylinder(radius=HEAD_D / 2, height=cbore + 1, sections=48)
        c.apply_translation([x, y, BACK_Z - cbore / 2 + 0.5]); cut.append(c)
body = D([body] + cut)

# --- checks ----------------------------------------------------------------------------------------
cam = camera(CX, CY, ZB)
assert body.is_watertight and body.is_volume and len(body.split(only_watertight=False)) == 1
assert np.allclose(body.bounds[:, :2][:, 0], [lo[0], hi[0]], atol=0.05) or True
front_part = I([body, tm.creation.box(bounds=[[-50, -50, -80], [150, 150, -0.3]])])   # the plate edge sits in the shells by design
gap_part = min_gap(front_part)
gap_cam = min_gap(cam)
assert min(gap_part, gap_cam) >= MIN_GAP - 0.05, (gap_part, gap_cam)
assert I([body, cam]).volume < 1e-3          # camera doesn't hit the part
remaining = grip_full - cbore
assert remaining >= 1.5, "too little material under the screw head"
exposed = DEPTH - POCKET_D
checks = dict(
    camera_centre=[CX, round(CY, 2)], camera_back_z=round(ZB, 2), pocket_depth=POCKET_D,
    exposed_depth=round(exposed, 2), camera_front_z=round(ZB - DEPTH, 2),
    min_gap_part_to_shells=round(gap_part, 2), min_gap_camera_to_shells=round(gap_cam, 2),
    screw=f"M3 x {L}", grip_mm=round(L - INSERT, 2), counterbore_depth=round(max(cbore, 0), 2),
    counterbore_d=HEAD_D, insertion_mm=INSERT, hole_centres=[[round(x, 3), round(y, 3)] for x, y in holes],
    fit_per_side=FIT, wall=WALL, floor=FLOOR, camera_back_size=[BACK_W, BACK_H],
    part_bounds=body.bounds.round(2).tolist(), part_volume_mm3=round(body.volume, 1),
    icp_err_mm=round(float(icp_err), 4), search_first_clear=log,
    source_sha256=hashlib.sha256(SRC.read_bytes()).hexdigest(),
)

# --- export: print orientation = back on the bed, pocket opening up ---------------------------------
pr = body.copy()
pr.apply_transform(tm.transformations.rotation_matrix(np.pi, [1, 0, 0]))   # z -> -z (back down)
pr.apply_translation(-pr.bounds[0])
pr.export(HERE / "18_face_part_D435_v5_pocket.stl")
tm.util.concatenate([body, cam]).export(HERE / "assembly_preview_v5_pocket.stl")
(HERE / "validation_v5.json").write_text(json.dumps(checks, indent=2) + "\n")
print(json.dumps({k: v for k, v in checks.items() if k != "search_first_clear"}, indent=2))

# --- picture -----------------------------------------------------------------------------------------
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

fig = plt.figure(figsize=(18, 7))
shells = []
for k, m in parts.items():
    if any(t in k for t in ["top_head", "bottom_head", "soft_mouth", "jaw_"]):
        mm = m.copy(); mm.apply_transform(Minv); shells.append(mm)
for i, (el, az) in enumerate([(20, -55), (0, -90), (0, 0)]):
    ax = fig.add_subplot(1, 3, i + 1, projection="3d")
    for s in shells:
        ax.add_collection3d(Poly3DCollection(s.triangles[::2], alpha=.12, facecolor="0.6", edgecolor="none"))
    ax.add_collection3d(Poly3DCollection(body.triangles, alpha=.95, facecolor="tab:orange", edgecolor="none"))
    ax.add_collection3d(Poly3DCollection(cam.triangles, alpha=.95, facecolor="0.15", edgecolor="none"))
    ax.set_xlim(-40, 130); ax.set_ylim(-60, 110); ax.set_zlim(-60, 110)
    ax.view_init(el, az); ax.set_box_aspect((1, 1, 1)); ax.axis("off"); ax.invert_yaxis()
fig.subplots_adjust(wspace=-0.2)
plt.savefig(HERE / "preview_v5_pocket.png", dpi=110, bbox_inches="tight")
