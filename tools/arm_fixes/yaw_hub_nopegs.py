"""Shoulder yaw horn plate (part A) and horn hub (part B): pegs removed, screws further into the hub.

  part A  the 2 pegs on the end of the journal are cut off flush (they didn't fit), and the 2 M2 counterbores
          from the key end face go from CB_OLD to CB_NEW deep, so an M2x8's head sits 5.1 mm from the hub and
          the screw goes 2.9 mm into the hub's 3 mm insert (it was 2.25). The head's outer edge is then 0.1 mm
          below the 6803's inner ring, which turns with part A, so nothing rubs. The counterbore breaks 0.25 mm
          into the foot of the journal beside the key, below where the inner ring sits.
  part B  the 2 peg sockets are filled. The insert holes are unchanged.

Run from tools/arm_fixes:  python yaw_hub_nopegs.py <arms_dir> [out_dir]   (once only, after yaw_hub_inserts.py)
"""
import os, sys, numpy as np, trimesh
from yaw_6803 import to_man, to_tri, cyl
from yaw_horn_hub import PEG
from yaw_hub_inserts import pts, JOIN_R, CB_R, J1, SCREW

CB_OLD, CB_NEW = 6.2, 6.85
BEARING_BOTTOM = 6.95


def peg_pts():
    return [(PEG['r'] * np.cos(np.radians(a)), PEG['r'] * np.sin(np.radians(a))) for a in PEG['angles']]


def edit_a(A):
    for x, y in peg_pts():
        A = A - cyl(PEG['d'] / 2 + 0.3, J1, J1 + PEG['len'] + 1.0, x, y, 48)
    for x, y in pts(JOIN_R):
        A = A - cyl(CB_R, -1.0, CB_NEW, x, y, 48)
    return A


def edit_b(B):
    for x, y in peg_pts():
        B = B + cyl(PEG['socket_d'] / 2 + 0.05, 0.0, PEG['socket_depth'] + 0.05, x, y, 48)
    return B


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_yaw_nopegs')
    for side in ('left', 'right'):
        d = f'{side}/actuators/shoulder_yaw'
        for name, fn in (('hornplate', edit_a), ('horn_hub', edit_b)):
            t0 = trimesh.load(os.path.join(src, d, f'{side}_shoulder_yaw_{name}.stl'))
            M0 = to_man(t0); M = fn(M0)
            t = to_tri(M); t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            os.makedirs(os.path.join(out, d), exist_ok=True)
            t.export(os.path.join(out, d, f'{side}_shoulder_yaw_{name}.stl'))
            print(f'{d}/{side}_shoulder_yaw_{name}.stl: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}'
                  f'  +{(M - M0).volume():.1f} / -{(M0 - M).volume():.1f} mm3  z {t.bounds[0,2]:.2f}..{t.bounds[1,2]:.2f}')
    print(f'M2x{SCREW:.0f}: head at {CB_NEW}, tip {CB_NEW + SCREW:.2f}, {CB_NEW + SCREW - J1:.2f} mm into the hub; '
          f'{BEARING_BOTTOM - CB_NEW:.2f} mm from head to the inner ring')


if __name__ == '__main__':
    main()
