"""Shoulder yaw horn plate (part A) and horn hub (part B): M2x8 screws into M2 heat-set inserts in the hub.

Before, A and B were held by 2 x M2x12 from the key end face (2 mm counterbore in A, self-tapping into
1.6 mm pilots in B). With M2x8 screws they didn't reach B at all. Now:

  part A  the old holes are filled and new ones cut slightly further out (r JOIN_R instead of 6.5):
          M2 clearance (Ø2.1) right through, and the counterbore taken down to CB_DEPTH from the key end
          face (it was 2.0), so the head sits 5.75 mm from the hub and an M2x8 reaches 2.25 mm into the insert.
          The counterbore stays inside the hex key, below the Ø17 journal the 6803 presses onto.
  part B  the old pilots are filled and each gets a Ø3.2 x 3.2 hole for an M2 x 3 heat-set insert, pressed
          in from the face that meets part A (the face with the horn grooves), between the horn arms.

r JOIN_R = 7.0 balances the two thinnest walls: A's clearance hole to the journal surface, and B's insert
hole to the open middle of the hub's back.

Run from tools/arm_fixes:  python yaw_hub_inserts.py <arms_dir> [out_dir]   (once only)
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from yaw_6803 import to_man, to_tri, cyl, JOIN

OLD_R = JOIN['r']                     # 6.5
ANG = JOIN['angles']                  # 30, 210 (between the horn arms, 90 deg from the pegs)
JOIN_R = 7.0
CLEAR_R = 1.05                        # Ø2.1 clearance for M2
CB_R = 2.1                            # Ø4.2 counterbore for the M2 head (socket head Ø3.8, pan head Ø4.0)
CB_DEPTH = 6.2                        # from the key end face (key top is at 6.7, journal starts at 6.6)
J1 = 11.95                            # A/B interface, plate frame
INSERT_D, INSERT_DEPTH = 3.2, 3.2     # M2 x 3 heat-set insert, from the A-side face of the hub
SCREW = 8.0


def pts(r):
    return [(r * np.cos(np.radians(a)), r * np.sin(np.radians(a))) for a in ANG]


def edit_a(A):
    for x, y in pts(OLD_R):
        A = A + cyl(JOIN['clear_r'] + 0.05, 0.0, J1, x, y, 32) + cyl(JOIN['cb_r'] + 0.05, 0.0, JOIN['cb_depth'] + 0.05, x, y, 32)
    for x, y in pts(JOIN_R):
        A = A - cyl(CLEAR_R, -1.0, J1 + 1.0, x, y, 32) - cyl(CB_R, -1.0, CB_DEPTH, x, y, 48)
    return A


def edit_b(B):                         # hub file frame: z 0 = face against part A
    for x, y in pts(OLD_R):
        B = B + cyl(JOIN['pilot_r'] + 0.05, 0.0, 3.45, x, y, 32)
    for x, y in pts(JOIN_R):
        B = B - cyl(INSERT_D / 2, -1.0, INSERT_DEPTH, x, y, 48)
    return B


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_yaw_inserts')
    for side in ('left', 'right'):
        d = f'{side}/actuators/shoulder_yaw'
        for name, fn in (('hornplate', edit_a), ('horn_hub', edit_b)):
            M0 = to_man(trimesh.load(os.path.join(src, d, f'{side}_shoulder_yaw_{name}.stl')))
            M = fn(M0)
            t = to_tri(M); t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            os.makedirs(os.path.join(out, d), exist_ok=True)
            t.export(os.path.join(out, d, f'{side}_shoulder_yaw_{name}.stl'))
            print(f'{d}/{side}_shoulder_yaw_{name}.stl: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}'
                  f'  +{(M - M0).volume():.1f} / -{(M0 - M).volume():.1f} mm3')
    print(f'M2x{SCREW:.0f}: head at plate z {CB_DEPTH}, tip at {CB_DEPTH + SCREW:.2f}, {CB_DEPTH + SCREW - J1:.2f} mm into the hub')


if __name__ == '__main__':
    main()
