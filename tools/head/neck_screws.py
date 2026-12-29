"""Screw points in the bottom of the neck, so the head can be screwed to the torso top panel.

The torso's top_panel.stl has four M3 clearance holes (dia 3.4) round the neck hole, each with a boss
underneath, at (-18, +-22) and (22, +-22) in the robot frame. The neck foot of the head frame was solid
over them. This adds a dia 4.0 x 8 mm hole straight up into the foot over each one, for an M3 heat-set
insert pressed in from below. An M3x16 socket head goes up from under the top panel's boss into it.

Run from the repo root:
    python tools/head/neck_screws.py STL/head/frame_mm.stl STL/head/cameras/*/frame_mm.stl
Each file is changed in place. Run it once per file (it stops if a file already has the holes).
Needs numpy, trimesh, manifold3d.
"""
import sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh

HEAD_IN_ROBOT = np.array([3.9635, 0.0, -44.0])     # robot_assembly.scad: translate([3.9635,0,-44]) head
SCREWS = [(-18.0, 22.0), (-18.0, -22.0), (22.0, 22.0), (22.0, -22.0)]   # top panel holes, robot frame
HOLE_D, DEPTH, LEAD = 4.0, 8.0, 0.5               # M3 heat-set hole (as everywhere else), depth, chamfer


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def add_holes(path):
    m = trimesh.load(path)
    F = to_man(m)
    for xr, yr in SCREWS:
        x, y = xr - HEAD_IN_ROBOT[0], yr - HEAD_IN_ROBOT[1]
        loc, _, _ = m.ray.intersects_location([[x, y, 400.0]], [[0, 0, -1.0]])
        z0 = min(l[2] for l in loc)                                   # underside of the neck foot
        loc_side, _, _ = m.ray.intersects_location([[x + 3.5, y, 400.0]], [[0, 0, -1.0]])
        if z0 - min(l[2] for l in loc_side) > DEPTH / 2:              # centre much higher than beside it
            sys.exit(f'{path}: already has the neck screw holes')
        F = F - Manifold.cylinder(DEPTH + 2, HOLE_D / 2, HOLE_D / 2, 48).translate((x, y, z0 - 2))
        F = F - Manifold.cylinder(LEAD + 2, HOLE_D / 2 + LEAD + 2, HOLE_D / 2, 48).translate((x, y, z0 - 2))
    t = to_tri(F)
    t.export(path)
    print(f'{path}: 4 holes, watertight={t.is_watertight}, bodies={t.body_count}')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for p in sys.argv[1:]:
        add_holes(p)
