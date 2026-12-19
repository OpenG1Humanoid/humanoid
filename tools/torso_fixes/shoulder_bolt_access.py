"""Screwdriver access to the shoulder blocks' frame bolts, like the top panel has.

Each shoulder block is held to the 2020 top rails by 4 vertical M5 bolts through the 8 mm base flange
(the Ø5.5 holes). Their heads sit inside the block, under the domed skin, so there was no way to reach
them. The top panel has a tube over each of its bolts, open at the top, so a hex key goes straight down;
this gives the shoulder blocks the same:

  over every flange bolt, a Ø BORE_D shaft from the bolt seat (flange top) straight up through the dome,
  lined with a WALL mm tube so the bolt drops straight onto its hole and can't fall into the block.
  The tube is trimmed to just under the block's outer skin, so the outer shape doesn't change (only the hole shows).

Nothing else changes. On the bolt at the back, next to the hatch (x -39, |y| 75), the shaft passes the
servo pocket wall and the M3 insert boss beside it; at least 2.3 mm of plastic is left round that insert.

Run:  python shoulder_bolt_access.py <torso_frame_dir> [out_dir]      (writes the blocks and print/ copies)
Run it once only. Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh

BORE_D = 9.6        # M5 socket head (Ø8.5) drops down it; same as the block's other bolt counterbores
WALL = 2.0
SEAT_PROBE_Z = 224.0   # a height inside the base flange, to find the Ø5.5 bolt holes


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    t = trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)
    t.merge_vertices()
    return t


def above_skin(m, x, y, half, step=0.2, drop=0.4):
    """solid occupying everything above the part's outer surface over a square round (x, y): the surface is
    sampled straight down, lowered by `drop` so a tube cut by it ends just inside the skin"""
    g = np.arange(-half, half + 1e-9, step); n = len(g)
    X, Y = np.meshgrid(x + g, y + g, indexing='ij')
    o = np.c_[X.ravel(), Y.ravel(), np.full(X.size, 500.0)]
    loc, idx, _ = m.ray.intersects_location(o, np.tile([0, 0, -1.0], (len(o), 1)), multiple_hits=False)
    Z = np.full(X.size, 0.0); Z[idx] = loc[:, 2]; Z = Z.reshape(n, n) - drop
    top = np.c_[X.ravel(), Y.ravel(), np.full(X.size, 500.0)]
    bot = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
    V = np.vstack([bot, top]); F = []
    k = lambda i, j, t=0: t * n * n + i * n + j
    for i in range(n - 1):
        for j in range(n - 1):
            F += [[k(i, j), k(i + 1, j), k(i + 1, j + 1)], [k(i, j), k(i + 1, j + 1), k(i, j + 1)]]               # bottom (faces down)
            F += [[k(i, j, 1), k(i + 1, j + 1, 1), k(i + 1, j, 1)], [k(i, j, 1), k(i, j + 1, 1), k(i + 1, j + 1, 1)]]
    for a in range(n - 1):                                                                           # four sides
        for (i0, j0, i1, j1) in ((a, 0, a + 1, 0), (n - 1, a, n - 1, a + 1), (a + 1, n - 1, a, n - 1), (0, a + 1, 0, a)):
            F += [[k(i0, j0), k(i0, j0, 1), k(i1, j1)], [k(i1, j1), k(i0, j0, 1), k(i1, j1, 1)]]
    t = trimesh.Trimesh(V, np.array(F), process=False)
    if t.volume < 0: t.invert()
    return Manifold(Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def rigid(a, b):
    """b = a @ R.T + t (the print copies are the same mesh, turned and moved)"""
    A, B = a.vertices, b.vertices
    ca, cb = A.mean(0), B.mean(0)
    U, S, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1; R = Vt.T @ U.T
    return R, cb - R @ ca


def build(src, out):
    for name in ('shoulder_block_L', 'shoulder_block_R'):
        m = trimesh.load(os.path.join(src, name + '.stl'))
        M = to_man(m)
        bolts = [p.mean(0) for p in M.slice(SEAT_PROBE_Z).to_polygons()
                 if len(p) > 12 and np.ptp(p[:, 0]) < 6.5 and np.ptp(p[:, 1]) < 6.5]
        assert len(bolts) == 4, bolts
        hull = to_man(m.convex_hull)
        N = M
        for x, y in bolts:
            loc, _, _ = m.ray.intersects_location([[x + 3.5, y, SEAT_PROBE_Z]], [[0, 0, 1.0]])
            seat = float(np.sort(loc[:, 2])[0])                       # flange top beside the hole
            R_out = BORE_D / 2 + WALL
            tube = Manifold.cylinder(120, R_out, R_out, 96).translate((x, y, seat - 0.01)) ^ hull
            tube = tube - above_skin(m, x, y, R_out + 1.0)
            bore = Manifold.cylinder(120, BORE_D / 2, BORE_D / 2, 96).translate((x, y, seat + 0.01))
            N = (N + tube) - bore
            print(f'  {name}: bolt at ({x:.1f}, {y:.1f}), seat z {seat:.2f}, shaft {120:.0f} mm up through the dome')
        t = to_tri(N)
        ok = t.is_watertight and t.body_count == 1
        os.makedirs(os.path.join(out, 'print'), exist_ok=True)
        t.export(os.path.join(out, name + '.stl'))
        p = trimesh.load(os.path.join(src, 'print', name + '.stl'), process=False)
        R, tr = rigid(trimesh.load(os.path.join(src, name + '.stl'), process=False), p)
        tp = t.copy(); tp.vertices = t.vertices @ R.T + tr
        tp.export(os.path.join(out, 'print', name + '.stl'))
        print(f'{name}: {"ok" if ok else "CHECK"}  {m.volume / 1000:.1f} -> {t.volume / 1000:.1f} cm3; '
              f'print copy on the bed at z {tp.bounds[0, 2]:.2f}')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    build(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else
          os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_bolt_access'))
