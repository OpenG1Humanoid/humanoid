"""Shoulder roll cap 2 mm thinner, taken off its outer face (the face towards the roll link's back ear).

The cap was 8.75 mm: a 5 mm seat for the 6803 idler bearing, open on the outer face, and a 3.75 mm plate
behind it. The holder's flange sits on the cap's inner face and the cap clamps it to the pitch link, so the
inner face stays where it is. Now:

  cap        the outer THIN mm are cut off, and the bearing seat (same Ø26.1 x 5) moves THIN mm in with it,
             so the plate behind the bearing is 1.75 mm. The ledge hole behind the bearing (clears the
             inner ring) is unchanged. The 4 flange screw counterbores still end where they did, so the
             screws are the same length (the counterbores are THIN mm shallower).
  idler pin  THIN mm longer at the tip, so it still goes right through the bearing (cut in the plain part of
             the journal, the top moved up and the gap filled with the same tube section).

The files keep their frames, so arm_assembly.scad is unchanged; the cap's print face (the inner face) is
unchanged, its outer face is now at file z THIN (slicers drop it onto the bed either way, it prints the same
way up as before).

Run from tools/arm_fixes:  python roll_cap_thin.py <arms_dir> [out_dir]   (once only)
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold
from yaw_6803 import to_man, to_tri, cyl

THIN = 2.0
CAP_T = 8.75          # cap thickness; file frame z 0 = outer face, z CAP_T = inner face
SEAT_R, SEAT_W = 13.05, 5.0
PIN_CUT = 12.4        # pin file frame, in the plain journal (tip at 14.35)


def box_z(z0, z1, r=60.0):
    return Manifold.cube((2 * r, 2 * r, z1 - z0)).translate((-r, -r, z0))


def fit_circle(d):
    x, y = d[:, 0], d[:, 1]
    cx, cy, c = np.linalg.lstsq(np.c_[2 * x, 2 * y, np.ones(len(x))], x * x + y * y, rcond=None)[0]
    return cx, cy, np.sqrt(c + cx * cx + cy * cy)


def seat_centre(cap):
    """Centre of the existing bearing seat (least-squares circle fit, not the vertex mean)."""
    s = cap.section(plane_origin=[0, 0, 1.0], plane_normal=[0, 0, 1])
    fits = [fit_circle(d) for d in s.discrete]
    cx, cy, r = min(fits, key=lambda f: abs(f[2] - SEAT_R))
    assert abs(r - SEAT_R) < 0.05, r
    return cx, cy


def edit_cap(t):
    cx, cy = seat_centre(t)
    C = to_man(t)
    C = C ^ box_z(THIN, CAP_T + 1.0)
    C = C - cyl(SEAT_R, THIN - 1.0, THIN + SEAT_W, cx, cy, 192)
    return C, (cx, cy)


def edit_pin(t):
    P = to_man(t)
    lo = P ^ box_z(-1.0, PIN_CUT)
    hi = (P ^ box_z(PIN_CUT, 100.0)).translate((0, 0, THIN))
    mid = P.slice(PIN_CUT).extrude(THIN).translate((0, 0, PIN_CUT))
    return lo + mid + hi


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_roll_cap')
    for side in ('left', 'right'):
        d = f'{side}/actuators/shoulder_roll'
        for name in ('cap', 'idler_pin'):
            t0 = trimesh.load(os.path.join(src, d, f'{side}_shoulder_roll_{name}.stl'))
            if name == 'cap':
                M, c = edit_cap(t0)
            else:
                M = edit_pin(t0)
            t = to_tri(M); t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            os.makedirs(os.path.join(out, d), exist_ok=True)
            t.export(os.path.join(out, d, f'{side}_shoulder_roll_{name}.stl'))
            print(f'{d}/{side}_shoulder_roll_{name}.stl: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}'
                  f'  {t0.volume / 1000:.2f} -> {t.volume / 1000:.2f} cm3  z {t.bounds[0, 2]:.2f}..{t.bounds[1, 2]:.2f}')


if __name__ == '__main__':
    main()
