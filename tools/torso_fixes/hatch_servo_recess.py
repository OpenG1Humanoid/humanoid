"""Shoulder hatches: a recess on the underside for the shoulder pitch servo's case top.

The hatch's underside sat 0.6 mm above the top of the modelled DS3235 case (40 x 20 x 38.5 mm). A real servo
standing 1-2 mm taller pushed the hatch out, so it stood proud of the shoulder block and the arm wouldn't go on.

This cuts a servo-shaped recess (the case footprint + CLEAR all round) DEPTH mm up into the hatch's underside,
in the shoulder pitch joint frame. Over most of the footprint the hatch is 6-9 mm thick, so that leaves 6.4 mm
or more. The thin ring round the horn opening (2.4 mm) lies inside the footprint, so the recess takes it out
there and the horn opening just gets bigger over the servo. Outside the footprint nothing changes: the hatch's
outside, edges, fit gap and screw holes are as they were.

The hatch prints on this face, so the recess just opens onto the bed (no supports).

Run:  python hatch_servo_recess.py <torso_frame_dir> [out_dir]    (writes hatch_L/R and their print/ copies)
Run it once only. Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from shoulder_bolt_access import to_man, to_tri
from manifold3d import Manifold

# shoulder pitch joint frame (left), from robot_assembly.scad: y is the servo's output axis, pointing outward
O = np.array([3.9563, 100.22, 247.78])
R = np.array([[1, 0, 0], [0, 0.961246, -0.275692], [0, 0.275692, 0.961246]])
SERVO_X = (-30.05, 10.05)   # case length, from the 49.5 mm ear-insert pattern (spline 10 mm from the front end)
SERVO_Z = (-10.0, 10.0)
CLEAR = 0.5
UNDERSIDE_Y = -10.05        # hatch underside over the servo
DEPTH = 3.0                 # up to y -7.05: room for a case up to ~3 mm taller than the model


def joint(side):
    J = np.eye(4); J[:3, :3] = R; J[:3, 3] = O
    if side == 'R':
        J = np.diag([1, -1, 1, 1]) @ J
    return J


def kabsch(A, B):
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    Rk = Vt.T @ np.diag([1, 1, d]) @ U.T
    T = np.eye(4); T[:3, :3] = Rk; T[:3, 3] = cb - Rk @ ca
    return T


def cutter(side):
    x0, x1 = SERVO_X[0] - CLEAR, SERVO_X[1] + CLEAR
    z0, z1 = SERVO_Z[0] - CLEAR, SERVO_Z[1] + CLEAR
    y0, y1 = UNDERSIDE_Y - 5, UNDERSIDE_Y + DEPTH
    box = Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])
    return box.transform(joint(side)[:3, :])


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_hatch_recess')
    os.makedirs(os.path.join(out, 'print'), exist_ok=True)
    for side in ('L', 'R'):
        name = f'hatch_{side}.stl'
        a = trimesh.load(os.path.join(src, name)); b = trimesh.load(os.path.join(src, 'print', name))
        K = kabsch(a.vertices, b.vertices)
        assert np.abs(trimesh.transform_points(a.vertices, K) - b.vertices).max() < 1e-3
        H0 = to_man(a); C = cutter(side)
        assert C.volume() > 0
        H = H0 - C
        t = to_tri(H)
        if t.body_count > 1:
            t = max(t.split(only_watertight=False), key=lambda m: abs(m.volume))
        print(f'{name}: removed {(H0.volume() - H.volume()):.0f} mm3, '
              f'{"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}, {t.volume / 1000:.2f} cm3')
        t.export(os.path.join(out, name))
        p = t.copy(); p.apply_transform(K); p.export(os.path.join(out, 'print', name))


if __name__ == '__main__':
    main()
