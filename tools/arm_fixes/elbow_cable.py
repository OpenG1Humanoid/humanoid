"""Servo lead holes, plug-sized: elbow servo (upper arm) and wrist roll servo (forearm).

The elbow servo's lead leaves the end of the case that does NOT face the shoulder (the spline end,
the -x end of the elbow holder), low down next to the bottom cover. Until now that end of the holder
only had a small notch into the floor groove, which ran the other way to the shoulder-side exit slot,
and nothing went out through the upper arm there.

This cuts one 11 x 6 mm hole (rounded corners) from that end of the servo pocket straight out along
the servo's long axis, through the holder's end wall and through the upper-arm lobe to the outside,
so the lead and its 3-pin plug can be pushed straight out. Nothing else changes.

Wrist roll: the hole goes from the shaft end of the pocket (-x end of the wrist roll holder), low down
next to the servo's bottom cover, straight out along the servo through the holder's end wall and the
forearm (elbow link), on the opposite side of the forearm from the old 6 mm channel.

Run from tools/arm_fixes:  python elbow_cable.py <arms_dir> [out_dir] [elbow] [wrist_roll]
    python elbow_cable.py check <arms_dir>     # path clear; the next link's clearance over its range
Re-running on parts that already have a hole changes nothing (the same hole is cut again).
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh

# in each holder's own frame. elbow: pocket x -20.4..20.4, spline end at -x, floor at z 38.6.
# wrist roll: pocket x -6.5..17.0, spline (shaft) end at -x, hole at the -x end, floor at z 23.6.
HOLE = dict(w=11.0, h=6.0, r=1.5, z_bottom=32.6, x_in=-20.0, x_out=-60.0)
JOINTS = {
    'elbow':      dict(hole=HOLE, holder='elbow', link='shoulder_yaw_link', link_copy='shoulder_yaw',
                       moving='elbow_link', axis=[0, 1, 0], rng=(-60, 120), y_c=0.0),
    'wrist_roll': dict(hole=dict(w=11.0, h=6.0, r=1.5, z_bottom=17.6, x_in=-6.0, x_out=-60.0),
                       holder='wrist_roll', link='elbow_link', link_copy='elbow',
                       moving='wrist_roll_link', axis=[1, 0, 0], rng=(-113, 113), y_c=-2.9),
}


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def hole_prism(H=HOLE, y_c=0.0):
    x0, x1 = sorted((H['x_in'], H['x_out'])); L = x1 - x0
    cs = []
    for y in (y_c - H['w'] / 2 + H['r'], y_c + H['w'] / 2 - H['r']):
        for z in (H['z_bottom'] + H['r'], H['z_bottom'] + H['h'] - H['r']):
            # cylinder along x
            c = Manifold.cylinder(L, H['r'], H['r'], 32).rotate((0, 90, 0)).translate((x0, y, z))
            cs.append(c)
    return Manifold.batch_hull(cs)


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


def files(side, J):
    return dict(cart=f'{side}/actuators/{J["holder"]}/{side}_{J["holder"]}_cartridge.stl',
                arm=f'{side}/links/{side}_{J["link"]}.stl',
                arm_copy=f'{side}/actuators/{J["link_copy"]}/{side}_{J["link"]}.stl')


def build(src, out, joints):
  for jn in joints:
    J = JOINTS[jn]
    for side in ('left', 'right'):
        sg = 1.0 if side == 'left' else -1.0
        P = hole_prism(J['hole'], sg * J['y_c'])
        W = world(src, side); F = files(side, J)
        T = np.linalg.inv(W[f'{side}_{J["link"]}']) @ W[f'{side}_{J["holder"]}_cartridge']   # holder -> link
        C = to_man(trimesh.load(os.path.join(src, F['cart'])))
        C2 = C - P
        Y = trimesh.load(os.path.join(src, F['arm']))
        Ym = to_man(Y); Y2 = Ym - P.transform(T[:3, :])
        for rel, M, old in ((F['cart'], C2, C), (F['arm'], Y2, Ym)):
            t = to_tri(M)
            ok = t.is_watertight and t.body_count == 1
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
            t.export(os.path.join(out, rel))
            print(f'{rel}: {"ok" if ok else "CHECK"}  removed {old.volume() - M.volume():.0f} mm3')
        # the print copy of the upper arm in actuators/shoulder_yaw is the same mesh, only translated
        Yc = trimesh.load(os.path.join(src, F['arm_copy']))
        t = to_tri(Y2); t.apply_translation(Yc.bounds[0] - Y.bounds[0])
        os.makedirs(os.path.dirname(os.path.join(out, F['arm_copy'])), exist_ok=True)
        t.export(os.path.join(out, F['arm_copy']))


def check(arms, joints):
  for jn in joints:
    J = JOINTS[jn]; H = J['hole']; out_dir = 1.0 if H['x_out'] > H['x_in'] else -1.0
    for side in ('left', 'right'):
        sg = 1.0 if side == 'left' else -1.0
        P = hole_prism(H, sg * J['y_c'])
        W = world(arms, side); F = files(side, J)
        inv = np.linalg.inv(W[f'{side}_{J["holder"]}_cartridge'])
        C = to_man(trimesh.load(os.path.join(arms, F['cart'])))
        Y = trimesh.load(os.path.join(arms, F['arm'])); Y.apply_transform(inv @ W[f'{side}_{J["link"]}'])
        Ym = to_man(Y)
        block = (P ^ C).volume() + (P ^ Ym).volume()
        # where the hole comes out of the link: last link material along the hole
        # moving part over its range: how close to the hole it comes (along the hole axis)
        M0 = trimesh.load(os.path.join(arms, f'{side}/links/{side}_{J["moving"]}.stl'))
        nearest = None
        for deg in range(J['rng'][0], J['rng'][1] + 1, 5):
            M = M0.copy()
            R = trimesh.transformations.rotation_matrix(np.radians(deg), J['axis'])
            M.apply_transform(inv @ W[f'{side}_{J["moving"]}'] @ R)
            I = P ^ to_man(M)
            if I.volume() > 0.01:
                xs = np.asarray(I.to_mesh().vert_properties)[:, 0]
                d = xs.min() if out_dir > 0 else -xs.max()
                nearest = d if nearest is None else min(nearest, d)
        # outer end of the hole in the link = the far end of the link material inside the hole's footprint
        long = to_man(Y) ^ Manifold.cube((200, H['w'], H['h'])).translate((-100, sg * J['y_c'] - H['w'] / 2, H['z_bottom']))
        xs = np.asarray(long.to_mesh().vert_properties)[:, 0]
        surf = xs.max() if out_dir > 0 else -xs.min()
        print(f'{jn} {side}: hole path blocked by holder/link: {block:.2f} mm3; comes out of the link at '
              f'{surf:.1f} mm from the servo axis line; {J["moving"]} comes no closer than '
              + ('(never in the way)' if nearest is None else f'{nearest:.1f} mm') + f' over {J["rng"][0]}..{J["rng"][1]} deg')


def main():
    args = sys.argv[1:]
    joints = [a for a in args if a in JOINTS] or list(JOINTS)
    args = [a for a in args if a not in JOINTS]
    if len(args) > 1 and args[0] == 'check':
        return check(args[1], joints)
    if not args:
        sys.exit(__doc__)
    build(args[0], args[1] if len(args) > 1 else
          os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_elbow_cable'), joints)


if __name__ == '__main__':
    main()
