"""Part B horn clamps for the load-bearing horn connections.

Part A is the existing part, left as it is apart from 4 holes for M2 heat-set inserts (and, on the
elbow, a shallow round recess for the clamp). The horn is still glued into its pocket in part A as
before; part B is a ring that screws on over the horn arms, so the horn is trapped between A and B.
The horn's boss and the servo spline pass through the hole in the middle of B, and the servo's centre
screw goes in through the middle as before.

  shoulder pitch hub  (torso servo -> arm)      B sits on the hub face, towards the torso
  elbow disc          (upper arm -> forearm)     B sits in a recess in the disc face, flush with it

The wrists and the shoulder roll plate are left alone (held by brackets / the roll yoke).

Run from tools/arm_fixes:  python horn_clamps.py <src_arms_dir> [out_dir]
src_arms_dir must be the arm STLs from before this change (git commit 7aa2f41).
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh

INSERT = dict(d=3.2, depth=4.6)          # M2 heat-set insert (M2 x 3, OD ~3.5): hole dia, depth
SCREW_D = 2.3                            # M2 clearance through the clamp
CSK_D = 4.2                              # M2 countersunk head (dia 3.8, 90 deg) + clearance
SEG = 192

#           clamp outer R, clamp hole R, thickness, screw radius
HUB = dict(R=19.9, hole=9.2, t=2.0, r_screw=13.0)      # std horn; hub face has 8 mm to the torso block
ELB = dict(R=21.2, recess_R=21.4, hole=9.2, r_screw=15.0, horn_t=3.0)


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def cyl(r, z0, z1, x=0.0, y=0.0, seg=SEG):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def screw_pts(r, angle0):
    return [(r * np.cos(np.radians(angle0 + 90 * k)), r * np.sin(np.radians(angle0 + 90 * k))) for k in range(4)]


def clamp(R, hole, t, pts):
    """Part B in print orientation: horn-side face on the bed (z=0), countersinks on top."""
    B = cyl(R, 0, t) - cyl(hole, -1, t + 1)
    for x, y in pts:
        B = B - cyl(SCREW_D / 2, -1, t + 1, x, y, 48)
        h = (CSK_D - SCREW_D) / 2                                   # 90 deg countersink
        B = B - Manifold.cylinder(h + 0.01, SCREW_D / 2, CSK_D / 2 + 0.01, 48).translate((x, y, t - h))
        B = B - cyl(CSK_D / 2 + 0.01, t, t + 1, x, y, 48)
    return B


def insert_holes(M, pts, z_face):
    """M2 heat-set insert holes from a face at z_face, going down -z in the part's own frame"""
    for x, y in pts:
        M = M - cyl(INSERT['d'] / 2, z_face - INSERT['depth'], z_face + 1.0, x, y, 48)
    return M


def check(m, name):
    ok = m.is_watertight and m.body_count == 1 and m.is_winding_consistent
    print(f'  {name}: {"ok" if ok else "CHECK"}  {m.volume / 1000:.2f} cm3')
    return ok


def hits(m, o, d):
    loc, _, _ = m.ray.intersects_location([o], [d])
    return loc


# ---------------------------------------------------------------- hub and yaw plate (axis = local z)
def plate_pair(src, out, side, joint, name, P):
    rel = f'{side}/actuators/{joint}/{side}_{joint}_{name}.stl'
    m = trimesh.load(os.path.join(src, rel))
    top = float(m.bounds[1, 2])
    pts = screw_pts(P['r_screw'], 45.0)                               # between the horn arms (arms at 0/90)
    A = to_tri(insert_holes(to_man(m), pts, top))
    B = to_tri(clamp(P['R'], P['hole'], P['t'], pts))
    os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
    A.export(os.path.join(out, rel))
    brel = f'{side}/actuators/{joint}/{side}_{joint}_horn_clamp.stl'
    B.export(os.path.join(out, brel))
    print(rel, f'(face z={top:.2f})'); check(A, 'part A'); check(B, 'part B ' + os.path.basename(brel))
    # clamp sits on the face: print frame -> part A frame is a plain lift by `top`
    return {brel: np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, top], [0, 0, 0, 1.0]])}


# ---------------------------------------------------------------- elbow disc (axis = link y)
def elbow(src, out, side):
    sg = 1.0 if side == 'left' else -1.0
    rels = [f'{side}/links/{side}_elbow_link.stl', f'{side}/actuators/elbow/{side}_elbow_link.stl']
    E = trimesh.load(os.path.join(src, rels[0]))

    def depth(r, ang):                     # first hit along +sg*y from outside, as sg*y
        a = np.radians(ang)
        loc = hits(E, [r * np.cos(a), -sg * 10, r * np.sin(a)], [0, sg, 0])
        return float(min(sg * loc[:, 1])) if len(loc) else None
    angs = np.arange(0.0, 360.0, 0.5)
    d = np.array([depth(15.0, a) for a in angs])
    face = float(np.median(d)); floor = float(d.max())
    deep = d > face + 1.0
    # arm centre angles: centre of each run of 'deep' angles (circular)
    runs, cur = [], []
    for a, flag in zip(np.r_[angs, angs + 360], np.r_[deep, deep]):
        if flag: cur.append(a)
        elif cur: runs.append(np.mean(cur)); cur = []
    arm0 = sorted({round(r % 360, 1) for r in runs})[0] % 90.0
    horn_top = floor - ELB['horn_t']                                  # horn arms' servo-side face
    rec = horn_top - face                                             # recess depth = clamp thickness
    # local frame: origin on the axis at the horn top, z towards the servo (-sg*y), x = link x
    ez = np.array([0, -sg, 0.]); ex = np.array([1., 0, 0]); ey = np.cross(ez, ex)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2] = ex, ey, ez; T[:3, 3] = [0, sg * horn_top, 0]
    Ti = np.linalg.inv(T)
    # arm angle measured in the link x-z plane -> angle in the local x-y plane
    a = np.radians(arm0); wdir = np.array([np.cos(a), 0, np.sin(a)])
    arm_loc = np.degrees(np.arctan2(wdir @ ey, wdir @ ex))
    pts = screw_pts(ELB['r_screw'], arm_loc + 45.0)
    # clearance under every insert: disc must stay solid to the insert bottom + 1 mm
    for x, y in pts:
        p = T[:3, :3] @ np.array([x, y, 0.0]) + T[:3, 3]
        loc = hits(E, p + np.array([0, -sg * 30, 0]), [0, sg, 0])
        ys = sorted(sg * loc[:, 1])
        assert ys[0] <= face + 0.05 and ys[1] - horn_top > INSERT['depth'] + 1.0, (side, ys)
    Ml = to_man(E).transform(Ti[:3, :])                                # into the local frame
    Ml = Ml - cyl(ELB['recess_R'], -0.001, rec + 2.0)                 # recess from horn top out through the face
    Ml = insert_holes(Ml, pts, 0.0)
    A = to_tri(Ml.transform(T[:3, :]))
    B = to_tri(clamp(ELB['R'], ELB['hole'], rec, pts))
    # write the link and its print-oriented copy in actuators/elbow (same mesh, only translated)
    for rel in rels:
        Ei = trimesh.load(os.path.join(src, rel))
        t = (Ei.bounds[0] - E.bounds[0])
        Ai = A.copy(); Ai.apply_translation(t)
        os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
        Ai.export(os.path.join(out, rel))
    brel = f'{side}/actuators/elbow/{side}_elbow_horn_clamp.stl'
    B.export(os.path.join(out, brel))
    print(rels[0], f'(face {face:.2f}, pocket floor {floor:.2f}, recess {rec:.2f} deep, arms at {arm0:.1f} deg)')
    check(A, 'part A'); check(B, 'part B ' + os.path.basename(brel))
    # clamp print frame (horn-side face at z=0, head side z=rec) -> elbow link frame
    return {brel: T}


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_clamps')
    placements = {}
    for side in ('left', 'right'):
        placements.update(plate_pair(src, out, side, 'shoulder_pitch', 'hornhub', HUB))
        placements.update(elbow(src, out, side))
    np.save(os.path.join(out, 'clamp_placements.npy'), placements, allow_pickle=True)


if __name__ == '__main__':
    main()
