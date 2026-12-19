"""Shoulder yaw servo lead opening moved to the shaft end of the servo.

The upper arm (shoulder yaw link) had its plug-sized lead opening (12 x 7 mm, straight out through the
side) at the end of the yaw servo AWAY from the shaft (+x end of the shoulder yaw holder). The lead
on the servos used actually leaves the SHAFT end, so:

  * the old opening is filled back in, flush with the outside of the arm (the outside is rebuilt
    from the convex hull of the arm wall right round the opening, which follows the G1 surface there
    to within a few hundredths of a mm), and
  * the same opening is cut at the shaft end (-x end), from the end of the servo pocket straight out
    through the other side of the upper arm.

The holder itself needs no change: below its ear blocks it is open at both ends.

Run from tools/arm_fixes:  python yaw_cable_side.py <arms_dir> [out_dir]
    python yaw_cable_side.py check <arms_dir>
Needs numpy, trimesh, manifold3d. Works on the upper arm as it was with the opening at the +x end.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh

# in the shoulder yaw holder's frame (z down into the arm, shaft on the axis at x=0, servo x -6..17)
OLD = dict(x0=18.9, x1=45.0)                 # old opening: from the pocket end out through the +x side
NEW = dict(x0=-7.9, x1=-45.0)                # new opening: from just inside the pocket end (-8.15) out through the -x side
OPEN = dict(y=6.0, z0=30.6, z1=37.8)         # 12 wide, 7.2 tall, down next to the servo's bottom cover


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def box(x0, x1, y0, y1, z0, z1):
    xa, xb = sorted((x0, x1))
    return Manifold.cube((xb - xa, y1 - y0, z1 - z0)).translate((xa, y0, z0))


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


def edit(Ym):
    """Ym: upper arm in the holder frame"""
    # 1. fill the old opening: hull of the arm wall around it, clipped to the opening (+0.4 all round)
    chunk = Ym ^ box(14.0, 45.0, -14.0, 14.0, OPEN['z0'] - 4.0, OPEN['z1'] + 4.0)
    fill = chunk.hull() ^ box(OLD['x0'], OLD['x1'], -OPEN['y'] - 0.4, OPEN['y'] + 0.4,
                              OPEN['z0'] - 0.4, OPEN['z1'] + 0.2)
    Y2 = Ym + fill
    # 2. cut the new one at the shaft end
    Y2 = Y2 - box(NEW['x0'], NEW['x1'], -OPEN['y'], OPEN['y'], OPEN['z0'], OPEN['z1'])
    return Y2, fill


def run(src, out):
    for side in ('left', 'right'):
        W = world(src, side)
        T = np.linalg.inv(W[f'{side}_shoulder_yaw_cartridge']) @ W[f'{side}_shoulder_yaw_link']   # arm -> holder
        rel = f'{side}/links/{side}_shoulder_yaw_link.stl'
        copy = f'{side}/actuators/shoulder_yaw/{side}_shoulder_yaw_link.stl'
        Y = trimesh.load(os.path.join(src, rel))
        Ym = to_man(Y).transform(T[:3, :])
        Y2, fill = edit(Ym)
        t = to_tri(Y2.transform(np.linalg.inv(T)[:3, :]))
        ok = t.is_watertight and t.body_count == 1
        for r in (rel, copy):
            Yc = trimesh.load(os.path.join(src, r))
            tc = t.copy(); tc.apply_translation(Yc.bounds[0] - Y.bounds[0])
            os.makedirs(os.path.dirname(os.path.join(out, r)), exist_ok=True)
            tc.export(os.path.join(out, r))
        print(f'{rel} (+ {copy}): {"ok" if ok else "CHECK"}  filled {(Y2 - Ym).volume():.0f} mm3 at the +x end, '
              f'cut {(Ym - Y2).volume():.0f} mm3 at the shaft end')


def check(arms):
    for side in ('left', 'right'):
        W = world(arms, side)
        inv = np.linalg.inv(W[f'{side}_shoulder_yaw_cartridge'])
        Y = trimesh.load(os.path.join(arms, f'{side}/links/{side}_shoulder_yaw_link.stl'))
        Ym = to_man(Y).transform((inv @ W[f'{side}_shoulder_yaw_link'])[:3, :])
        C = to_man(trimesh.load(os.path.join(arms, f'{side}/actuators/shoulder_yaw/{side}_shoulder_yaw_cartridge.stl')))
        path = box(NEW['x0'] + 0.3, NEW['x1'], -OPEN['y'] + 0.3, OPEN['y'] - 0.3, OPEN['z0'] + 0.3, OPEN['z1'] - 0.3)
        old = box(OLD['x0'] + 0.3, 40.0, -OPEN['y'] + 0.3, OPEN['y'] - 0.3, OPEN['z0'] + 0.3, OPEN['z1'] - 0.3)
        print(f'{side}: new opening blocked by arm/holder {(path ^ Ym).volume() + (path ^ C).volume():.2f} mm3; '
              f'old opening filled {(old ^ Ym).volume():.0f} of {old.volume():.0f} mm3')


def main():
    if len(sys.argv) > 2 and sys.argv[1] == 'check':
        return check(sys.argv[2])
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    run(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else
        os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_yaw_cable'))


if __name__ == '__main__':
    main()
