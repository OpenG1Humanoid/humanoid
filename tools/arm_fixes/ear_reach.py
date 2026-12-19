"""Wrist pitch and wrist roll holders: let the micro servo's ears sit closer to its case top.

Some micro servos have their mounting ears nearer the top of the case than the MG90S the holders were
drawn for. In these two holders the ears then land on the screw blocks (the bracket connectors)
before the servo is home, so the servo stands proud and the cap won't close. This trims the blocks
on the side the ears bear on, by extending each ear slot past its old end:

  wrist pitch (servo goes in from the back, ears under the blocks): block undersides move up from
      z 19.4 to 22.6, i.e. ears may now sit as close as 1.0 mm below the case top (was 4.3 mm).
      The M2 pilot in the long block is deepened so the screw still has 5 mm to bite.
  wrist roll  (servo goes in from the front, bottom first, ears resting on the blocks): block faces
      move deeper, from z 7.8 to 11.0 (the same 3.2 mm), so the servo can sink further in.

Nothing else on the holders changes: the case-top seat, the floor, the flange and the cable path stay
where they are, so the spline and horn plate don't move.

Run from tools/arm_fixes:  python ear_reach.py <src_arms_dir> [out_dir]
src_arms_dir: the arm STLs before this change (git commit 7aa2f41). Needs numpy, trimesh, manifold3d.
`python ear_reach.py check <arms_dir>` puts a 33 mm micro servo ear (2.5 mm thick) at every height
it can now reach and checks it against the edited holder and the link it sits in (wrist pitch link /
forearm). The links already have their ear relief over the full new range, so they don't change.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, CrossSection, Mesh, JoinType

TRIM = 3.2                    # mm taken off the ear face of every block
PILOT_R = 0.8                 # M2 self-tapping pilot (1.6 mm)

# per holder: ear-slot level, a level where the pocket is only the servo body, old block face,
# pilot deepening (to z). In both holders the ear slot is below the block face in the part's own z.
HOLDERS = {
    'wrist_pitch': dict(link='wrist_pitch_link', link_copy='wrist_pitch', z_slot=19.0, z_body=22.0, face=19.4, x_boxes=[(-14.6, -8.4), (14.6, 20.6)],
                        pilot_to=27.6),
    'wrist_roll':  dict(link='elbow_link', link_copy='elbow', z_slot=7.2, z_body=9.5, face=7.8, x_boxes=[(-11.6, -6.4), (16.6, 22.6)],
                        pilot_to=None),
}
Y_BOX = (-9.6, 3.8)            # left side; mirrored for the right


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def boxes_cs(xb, sg=1.0):
    y0, y1 = (Y_BOX if sg > 0 else (-Y_BOX[1], -Y_BOX[0]))
    cs = CrossSection()
    for x0, x1 in xb:
        cs = cs + CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0))
    return cs


def ear_slot_cs(M, H, sg):
    """ear-slot outline: open at the slot level, solid at the body level, inside the end boxes"""
    box = boxes_cs(H['x_boxes'], sg)
    open_slot = box - M.slice(H['z_slot'])
    open_body = box - M.slice(H['z_body'])
    # shrink the body outline a touch so the cut runs cleanly into the pocket-end walls (no slivers)
    return open_slot - open_body.offset(-0.15, JoinType.Miter)


def pilot_centres(M, z, xb):
    """small round holes (M2 pilots) in the blocks at height z"""
    out = []
    m = to_tri(M)
    s = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    for e in s.discrete:
        c = e[:, :2].mean(0); r = np.linalg.norm(e[:, :2] - c, axis=1)
        if r.max() < 1.2 and any(x0 <= c[0] <= x1 for x0, x1 in xb):
            out.append(c)
    return out


def edit(M, H, sg):
    cs = ear_slot_cs(M, H, sg)
    new_face = H['face'] + TRIM
    z0, z1 = sorted([H['z_slot'], new_face])
    cut = cs.extrude(z1 - z0).translate((0, 0, z0))
    # pilots are found where they are now, before the trim
    zp = H['face'] + TRIM + 1.0
    pilots = pilot_centres(M, zp, H['x_boxes'])
    M2 = M - cut
    if H['pilot_to']:
        m = to_tri(M)
        for c in pilots:
            # deepen to pilot_to, but stop 0.6 mm under the top of the block it is in
            loc, _, _ = m.ray.intersects_location([[c[0], c[1], H['face'] + TRIM + 1.0]], [[0, 0, 1]])
            top = float(loc[:, 2].min())
            to = min(H['pilot_to'], top - 0.6)
            if to > top - 0.7 - 1e-6 and to > new_face:
                M2 = M2 - Manifold.cylinder(to - new_face, PILOT_R, PILOT_R, 32).translate((c[0], c[1], new_face))
    return M2, cut, new_face, pilots


def world(src, side):
    """part -> arm frame transforms at zero pose, read from arm_assembly.scad (see asm.py)"""
    os.environ['ARMS_SRC'] = src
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


def check(arms):
    for side in ('left', 'right'):
        sg = 1.0 if side == 'left' else -1.0
        W = world(arms, side)
        for joint, H in HOLDERS.items():
            C = to_man(trimesh.load(os.path.join(arms, f'{side}/actuators/{joint}/{side}_{joint}_cartridge.stl')))
            L = trimesh.load(os.path.join(arms, f'{side}/links/{side}_{H["link"]}.stl'))
            T = np.linalg.inv(W[f'{side}_{joint}_cartridge']) @ W[f'{side}_{H["link"]}']
            Lm = to_man(L).transform(T[:3, :])
            # servo body from the pocket at body level; ears 33 mm tip to tip, as wide as the body
            parts = (boxes_cs([(-30, 30)], sg) - C.slice(H['face'] + TRIM + 0.4)).decompose()   # pocket just past the new block face
            inner = [c for c in parts if c.bounds()[0] > -29 and c.bounds()[2] < 29]       # not the outside air
            body = max(inner, key=lambda c: c.area())                                 # the servo pocket
            x0, y0, x1, y1 = body.bounds()
            xc, yc = (x0 + x1) / 2, (y0 + y1) / 2
            worst = 0.0
            for z in np.arange(H['face'] - 2.6, H['face'] + TRIM - 2.5 + 1e-6, 0.4):
                ear = Manifold.cube((33.0, 11.6, 2.5)).translate((xc - 16.5, yc - 5.8, z))
                ear = ear - Manifold.cube((x1 - x0 - 0.4, 40, 10)).translate((x0 + 0.2, -20, z - 1))  # body part
                worst = max(worst, (ear ^ C).volume(), (ear ^ Lm).volume())
            print(f'{side} {joint}: ear from {H["face"] - 2.5:.1f} up to {H["face"] + TRIM:.1f}: '
                  f'worst overlap with holder/link {worst:.2f} mm3')


def main():
    if len(sys.argv) > 2 and sys.argv[1] == 'check':
        return check(sys.argv[2])
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_ears2')
    for side in ('left', 'right'):
        for joint, H in HOLDERS.items():
            rel = f'{side}/actuators/{joint}/{side}_{joint}_cartridge.stl'
            M = to_man(trimesh.load(os.path.join(src, rel)))
            M2, cut, new_face, pilots = edit(M, H, 1.0 if side == 'left' else -1.0)
            t = to_tri(M2)
            ok = t.is_watertight and t.body_count == 1
            os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
            t.export(os.path.join(out, rel))
            print(f'{rel}: {"ok" if ok else "CHECK"}  removed {M.volume() - M2.volume():.0f} mm3, '
                  f'block face {H["face"]} -> {new_face:.1f}, pilots {[tuple(np.round(p, 2)) for p in pilots]}')


if __name__ == '__main__':
    main()
