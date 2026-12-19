"""RealSense D455 cable route out of the head frame.

The D455's USB-C port is on the underside of the camera, so a straight USB-C plug points straight
down into the cradle floor. Its position along the camera wasn't known, so:

  1. The cradle floor gets a plug slot on each side of the tripod boss: 16 mm wide (front to back,
     covering the middle of the camera's 26 mm depth) and from 10 mm to 56 mm out from the centre
     on both sides, through the 3.5 mm floor. Whichever side the port is on, the plug goes straight
     down through the floor into the open space under the cradle. The tripod boss, the cradle walls
     and a rail of floor in front of and behind the slots are kept, so the camera still sits on its
     boss and is held by the 1/4-20 screw.
  2. The neck column gets a plug-sized opening (16 x 12 mm, rounded corners) in its front face,
     12-24 mm above the torso, straight into the existing Ø18 bore, so the cable goes from under the
     cradle back into the neck and down into the torso through the head socket. A USB-A plug
     (16 x 8) passes it, as well as the USB-C end.

The old Ø13 tube from the back of the cradle to the neck is left as it is (it still suits a
right-angle plug in the 9.7 mm gap under the camera).

Run from tools/head:  python camera_cable.py <STL/head dir> [out_dir]
Needs numpy, trimesh, manifold3d. Coordinates are the head frame's own (frame_mm.stl).
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh

FLOOR = dict(x=(72.0, 88.0), y_in=10.0, y_out=56.0, z=(370.0, 379.0), r=3.0)   # plug slots in the cradle floor
NECK = dict(x=(0.0, 40.0), y=8.0, z=(350.0, 362.0), r=3.0)                     # opening into the neck bore


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def rounded_box_z(x0, x1, y0, y1, z0, z1, r):
    """box with its vertical edges rounded (r), for the floor slots"""
    cs = [Manifold.cylinder(z1 - z0, r, r, 32).translate((x, y, z0))
          for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)]
    return Manifold.batch_hull(cs)


def rounded_box_x(x0, x1, y0, y1, z0, z1, r):
    """box with its edges along x rounded (r), for the neck opening"""
    cs = [Manifold.cylinder(x1 - x0, r, r, 32).rotate((0, 90, 0)).translate((x0, y, z))
          for y in (y0 + r, y1 - r) for z in (z0 + r, z1 - r)]
    return Manifold.batch_hull(cs)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_camera_cable')
    m = trimesh.load(os.path.join(src, 'frame_mm.stl'))
    M = to_man(m)
    F = FLOOR
    cut = Manifold()
    for s in (1, -1):
        y0, y1 = sorted((s * F['y_in'], s * F['y_out']))
        cut = cut + rounded_box_z(*F['x'], y0, y1, *F['z'], F['r'])
    N = NECK
    cut = cut + rounded_box_x(*N['x'], -N['y'], N['y'], *N['z'], N['r'])
    M2 = M - cut
    t = to_tri(M2)
    ok = t.is_watertight and t.body_count == 1
    os.makedirs(out, exist_ok=True)
    t.export(os.path.join(out, 'frame_mm.stl'))
    print(f'frame_mm.stl: {"ok" if ok else "CHECK"}  removed {M.volume() - M2.volume():.0f} mm3')


if __name__ == '__main__':
    main()
