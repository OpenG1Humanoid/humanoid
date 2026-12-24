"""Shoulder roll: deeper holes for the 4 servo ear screws, so the screws go fully home.

The standard servo's 4 ears are screwed from underneath, up through the ear into the step the ears sit
against (the step face is z 34.6 in the holder's frame):
  - spline end: M3 heat-set inserts in the holder. The insert hole was Ø4.0 x 6.05 mm and then solid,
    so a screw longer than ear + 6 mm bottomed out and its head stood 1-2 mm proud of the ear.
    The hole now carries on at Ø3.3 (screw clearance past the insert) to SPLINE_FLOOR mm short of the
    holder's front face: behind that face is the horn plate, which turns, so it can't go through.
  - far end: the screws go through the holder's thin tab and tap into the shoulder pitch link. The 2.5 mm
    pilot in the link is taken FAR_EXTRA mm deeper (solid link behind it).
Nothing else changes. Usable depth from the ear step: spline end 6.05 -> 7.9 mm, far end 8.4 -> 11.4 mm.

Run from tools/arm_fixes:  python roll_ear_depth.py <arms_dir> [out_dir]
Writes both holders and both shoulder pitch links. Run once only. Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold
from yaw_6803 import to_man, to_tri
from elbow_cable import world

STEP_PROBE = 35.3          # just past the ear step, inside the screw holes
SPLINE_FLOOR = 0.6         # plastic left in front of the horn plate
TIP_D = 3.3
FAR_EXTRA = 3.0
PILOT_D = 2.5


def build(src, out):
    for side in ('left', 'right'):
        W = world(src, side)
        rel_c = f'{side}/actuators/shoulder_roll/{side}_shoulder_roll_cartridge.stl'
        rel_l = f'{side}/links/{side}_shoulder_pitch_link.stl'
        C = to_man(trimesh.load(os.path.join(src, rel_c)))
        Lm = trimesh.load(os.path.join(src, rel_l))
        T = np.linalg.inv(W[f'{side}_shoulder_roll_cartridge']) @ W[f'{side}_shoulder_pitch_link']   # link -> holder
        L = to_man(Lm).transform(T[:3, :])
        holes = [p.mean(0) for p in C.slice(STEP_PROBE).to_polygons() if np.ptp(p[:, 0]) < 5 and len(p) > 10]
        assert len(holes) == 4, holes
        front = C.bounding_box()  # holder z extent
        for x, y in holes:
            probe = Manifold.cylinder(30, 0.3, 0.3, 16).translate((x, y, STEP_PROBE))
            hc = [c.bounding_box() for c in (C ^ probe).decompose()]
            if hc:                                    # spline end: insert hole, then solid holder up to its face
                bottom, face = hc[0][2], hc[0][5]
                C = C - Manifold.cylinder(face - SPLINE_FLOOR - bottom + 0.05, TIP_D / 2, TIP_D / 2, 48).translate((x, y, bottom - 0.05))
                print(f'  {side} spline end ({x:.1f},{y:.1f}): hole bottom {bottom:.2f} -> {face - SPLINE_FLOOR:.2f}, {SPLINE_FLOOR} mm before the face at {face:.2f}')
            else:                                     # far end: pilot in the link
                hl = [c.bounding_box() for c in (L ^ probe).decompose()]
                bottom = hl[0][2]
                L = L - Manifold.cylinder(FAR_EXTRA + 0.1, PILOT_D / 2, PILOT_D / 2, 48).translate((x, y, bottom - 0.1))
                print(f'  {side} far end ({x:.1f},{y:.1f}): pilot bottom {bottom:.2f} -> {bottom + FAR_EXTRA:.2f}')
        for rel, M in ((rel_c, C), (rel_l, L.transform(np.linalg.inv(T)[:3, :]))):
            t = to_tri(M); t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
            t.export(os.path.join(out, rel))
            print(f'{rel}: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}  {t.volume / 1000:.2f} cm3')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    build(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else
          os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_roll_ear_depth'))
