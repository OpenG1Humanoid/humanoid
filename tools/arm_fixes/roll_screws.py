"""Shorter screws from the shoulder roll yoke floor into the shoulder yaw horn plate key.

The two M3 screws that hold the yaw horn plate's key in its socket in the bottom of the shoulder roll
link used to be M3x50: their heads sat in a 3.6 mm counterbore at the yoke floor, so each screw ran
through ~47 mm of solid roll link before it reached the key's heat-set insert.

This takes the same Ø6.6 counterbore (same diameter, so the plastic round it is untouched) down to
10.6 mm above the socket, so an M3x16 socket head reaches 5 mm into the insert. The 10.6 mm of
plastic under each head is what the screw clamps; nothing else changes.

Run from tools/arm_fixes:  python roll_screws.py <arms_dir> [out_dir]
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh

CB_R = 3.3              # existing counterbore radius (M3 socket head is 5.5 across)
SEAT_Z = -85.5          # new head seat, roll-link z. Socket ceiling is at -96.1, key face -96.5
OLD_SEAT_Z = -49.2      # existing seat (yoke floor top -45.6, minus 3.6)
SCREW = 16              # M3 length that now reaches 5 mm into the key's insert (insert hole ends at -102.5)


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def world(src, side):
    os.environ['ARMS_SRC'] = src
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import asm
    md = asm.mods(side); parent = {v['child']: k for k, v in md.items() if v['child']}
    W = {}
    for k, v in md.items():
        C = md[k]['M']; kk = k
        while kk in parent:
            kk = parent[kk]; C = md[kk]['M'] @ C
        W[k] = C
        for p, Mp in v['parts'].items():
            W[p] = C @ Mp
    return W


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_roll_screws')
    for side in ('left', 'right'):
        W = world(src, side)
        T = np.linalg.inv(W[f'{side}_shoulder_roll_link']) @ W[f'{side}_shoulder_yaw_hornplate']
        pts = [(T @ np.array([0.0, s * 6.5, 0.0, 1.0]))[:3] for s in (1, -1)]       # key inserts (horn local)
        key_face = pts[0][2]
        tip = SEAT_Z - SCREW
        for rel in (f'{side}/links/{side}_shoulder_roll_link.stl',
                    f'{side}/actuators/shoulder_roll/{side}_shoulder_roll_link.stl'):
            R = to_man(trimesh.load(os.path.join(src, rel)))
            R2 = R
            for p in pts:
                R2 = R2 - Manifold.cylinder(OLD_SEAT_Z + 0.5 - SEAT_Z, CB_R, CB_R, 64).translate((p[0], p[1], SEAT_Z))
            t = to_tri(R2)
            ok = t.is_watertight and t.body_count == 1
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
            t.export(os.path.join(out, rel))
            print(f'{rel}: {"ok" if ok else "CHECK"}  removed {R.volume() - R2.volume():.0f} mm3; head seat '
                  f'{OLD_SEAT_Z} -> {SEAT_Z}, {SEAT_Z - (key_face + 0.4):.1f} mm under the head; '
                  f'M3x{SCREW} tip {key_face - tip:.1f} mm into the key')


if __name__ == '__main__':
    main()
