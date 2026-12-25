"""Wrist roll: a lip under the 6805 so the wrist can't pull the bearing out of the cap.

The 6805 was pressed into the cap from below (the wrist side) up against a ledge, with nothing under it, so
the hand's weight pulled the plate, the bearing and the whole wrist straight out of the cap. Now the cap's
opening at the bottom is smaller than the bearing:

  cap        a lip ring under the bearing's outer ring: Ø LIP_ID hole (clears the turning inner ring and
             the plate), LIP_T thick, out to r LIP_OR where it joins the cap's bottom face. The bearing now
             goes in from the TOP, so the ledge above it is removed (the seat, same Ø37.1, runs right through).
             The bearing can't come up either: the horn plate's shoulder sits 0.2 mm above its inner ring.
  wrist roll link   the lip hangs LIP_T - (gap) below where the cap ended, so the top of the wrist roll
             link (which turns under it) gets a matching annular groove with CLEAR all round.

Both copies of the wrist roll link are edited (links/ and the print copy in actuators/wrist_roll/).

Printing: the lip is on the face the cap used to print on, so the cap file is turned over (FLIP): it now prints
on its flat top face (the one against the holder), with the lip last, a 2.25 mm overhang into the bore.
arm_assembly.scad is updated to match (its multmatrix for the cap is multiplied by the inverse flip).

Run from tools/arm_fixes:  python wrist_roll_lip.py <arms_dir> [out_dir]   (once only)
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold
from yaw_6803 import to_man, to_tri, cyl
from elbow_cable import world

SEAT_R = 18.55        # 6805 OD 37 + 0.1
BRG_BOT = -13.8       # bearing 7 mm, top against the old ledge at -6.8 (holder frame)
LIP_ID = 32.6         # covers the outer ring (Ø37 to ~Ø33.3); clears the turning inner ring (Ø ~28.6) by 1.9 mm
LIP_T = 1.6
LIP_OR = 20.2         # joins the cap's bottom face (-12.85) beyond the seat
CAP_BOT = -12.85
CLEAR = 0.4


def ring(r0, r1, z0, z1, x, y):
    return cyl(r1, z0, z1, x, y, 192) - cyl(r0, z0 - 1, z1 + 1, x, y, 192)


def axis(cap):
    """Seat centre: least-squares circle through the seat wall at z -10 (holder frame)."""
    pts = []
    for a in range(0, 360, 10):
        d = np.r_[np.cos(np.radians(a)), np.sin(np.radians(a)), 0]
        loc, _, _ = cap.ray.intersects_location([[0, -3, -10]], [d])
        pts.append(loc[np.argmin(np.linalg.norm(loc - [0, -3, -10], axis=1))][:2])
    p = np.array(pts); x, y = p[:, 0], p[:, 1]
    cx, cy, c = np.linalg.lstsq(np.c_[2 * x, 2 * y, np.ones(len(x))], x * x + y * y, rcond=None)[0]
    r = np.sqrt(c + cx * cx + cy * cy); assert abs(r - SEAT_R) < 0.05, r
    return cx, cy


def kabsch(A, B):
    ca, cb = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = cb - R @ ca; return T


FLIP = np.array([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]], float)   # turn over about x


def flip_for(t):
    F = FLIP.copy(); F[2, 3] = t.bounds[1, 2]          # new z = top - old z, so the old top face lands on z 0
    return F


def patch_scad(src, side, F):
    import re
    p = os.path.join(src, 'arm_assembly.scad'); s = open(p).read()
    name = f'{side}/actuators/wrist_roll/{side}_wrist_roll_cap.stl'
    m = re.search(r'multmatrix\((\[\[.*?\]\])\) import\("' + re.escape(name), s)
    M = np.array(eval(m.group(1))) @ np.linalg.inv(F)
    txt = '[' + ','.join('[' + ','.join(f'{v:.6f}' for v in row) + ']' for row in M) + ']'
    return s[:m.start(1)] + txt + s[m.end(1):]


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_wrist_lip')
    for side in ('left', 'right'):
        W = world(src, side); sys.modules.pop('asm', None)
        H = np.linalg.inv(W[f'{side}_wrist_roll_cartridge'])
        d = f'{side}/actuators/wrist_roll'
        capf = os.path.join(src, d, f'{side}_wrist_roll_cap.stl')
        Tc = H @ W[f'{side}_wrist_roll_cap']
        cap = trimesh.load(capf); cap.apply_transform(Tc)
        x, y = axis(cap)
        C0 = to_man(cap)
        lip = ring(LIP_ID / 2, LIP_OR, BRG_BOT - LIP_T, CAP_BOT + 0.05, x, y)
        C = C0 + lip - cyl(SEAT_R, BRG_BOT, 1.0, x, y, 192)
        groove = ring(LIP_ID / 2 - CLEAR, LIP_OR + CLEAR, BRG_BOT - LIP_T - CLEAR, BRG_BOT + 2.0, x, y)
        F = flip_for(to_tri(C.transform(np.linalg.inv(Tc)[:3, :])))
        outs = [(os.path.join(d, f'{side}_wrist_roll_cap.stl'), C.transform((F @ np.linalg.inv(Tc))[:3, :]), C0.transform((F @ np.linalg.inv(Tc))[:3, :]))]
        os.makedirs(out, exist_ok=True)
        scad = patch_scad(src if side == 'left' else out, side, F)
        open(os.path.join(out, 'arm_assembly.scad'), 'w').write(scad)
        lk = f'{side}/links/{side}_wrist_roll_link.stl'
        Tl = H @ W[f'{side}_wrist_roll_link']
        L0t = trimesh.load(os.path.join(src, lk)); L0t.apply_transform(Tl)
        L0 = to_man(L0t); L = L0 - groove
        outs.append((lk, L.transform(np.linalg.inv(Tl)[:3, :]), L0.transform(np.linalg.inv(Tl)[:3, :])))
        cp = os.path.join(d, f'{side}_wrist_roll_link.stl')
        a = trimesh.load(os.path.join(src, lk)); b = trimesh.load(os.path.join(src, cp))
        K = kabsch(a.vertices, b.vertices); assert np.abs(trimesh.transform_points(a.vertices, K) - b.vertices).max() < 1e-3
        outs.append((cp, outs[-1][1].transform(K[:3, :]), outs[-1][2].transform(K[:3, :])))
        print(f'{side}: axis ({x:.2f}, {y:.2f}); cap +{(C - C0).volume():.0f} / -{(C0 - C).volume():.0f} mm3, link -{(L0 - L).volume():.0f} mm3')
        for rel, M, M0 in outs:
            t = to_tri(M); t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True); t.export(os.path.join(out, rel))
            print(f'  {rel}: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}  {t.volume / 1000:.2f} cm3')


if __name__ == '__main__':
    main()
