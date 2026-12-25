"""Shared helpers for the smart head panels (tools/smart_head).

All panel work is done in the head frame (millimetres, the frame `STL/head/*.stl` are in). Each feature is
placed in a local frame on its panel:

    t  horizontal, along the panel (tangent to the head), t = n x z so (t, n, z) is right-handed
    n  horizontal, out of the head (the panel's outward direction at its centre)
    z  up

`Frame.M(...)` turns local (t, n, z) solids into head-frame Manifolds. Needs numpy, trimesh, manifold3d.
"""
import os, numpy as np, trimesh
from manifold3d import Manifold, Mesh, CrossSection, JoinType

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
HEAD = os.path.join(REPO, 'STL', 'head')


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    t = trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=True)
    return t


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl_z(r, z0, z1, x=0.0, y=0.0, seg=64):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def rounded_rect(w, h, r, seg=24):
    r = min(r, w / 2 - 1e-3, h / 2 - 1e-3)
    return CrossSection.square((w - 2 * r, h - 2 * r)).translate((-(w / 2 - r), -(h / 2 - r))).offset(r, JoinType.Round, 2.0, seg)


def slot2d(length, width, seg=24):
    """Stadium along x, centred, total length `length` (end to end)."""
    return rounded_rect(max(length, width + 1e-3), width, width / 2, seg)


class Frame:
    """Local frame on a panel: origin o, unit axes t, n, z (columns)."""

    def __init__(self, o, t, n, z=(0, 0, 1)):
        self.o = np.asarray(o, float)
        self.t = np.asarray(t, float) / np.linalg.norm(t)
        self.n = np.asarray(n, float) / np.linalg.norm(n)
        self.z = np.asarray(z, float) / np.linalg.norm(z)

    @property
    def R(self):
        return np.c_[self.t, self.n, self.z]

    def M(self, solid):
        """Local solid (x=t, y=n, z=z) to head frame."""
        A = np.c_[self.R, self.o]
        return solid.transform(A)

    def to_local(self, p):
        return (np.asarray(p, float) - self.o) @ self.R

    def to_world(self, q):
        return self.o + np.asarray(q, float) @ self.R.T


def panel_frame(panel, head_axis=(-18.0, 0.0)):
    """Frame at the panel's centroid, n = horizontal direction away from the head's vertical axis."""
    c = panel.centroid
    n = np.r_[c[0] - head_axis[0], c[1] - head_axis[1], 0.0]
    n /= np.linalg.norm(n)
    t = np.cross(n, [0, 0, 1.0])
    return Frame(c, t, n)


def outer_n(panel, F, t, z):
    """n-offset (in frame F) of the panel's outer and inner surface at local (t, z), or None."""
    o = F.to_world([t, 80.0, z])
    loc, _, _ = panel.ray.intersects_location([o], [-F.n])
    if not len(loc):
        return None
    s = F.to_local(loc)[:, 1]
    return s.max(), s.min()


def envelope(panel, F, depth=60.0):
    """Convex solid bounded by the panel's (convex) outer surface, reaching `depth` into the head. Anything
    intersected with it can't stick out through the outside of the panel."""
    v = panel.vertices
    hull = trimesh.convex.convex_hull(np.vstack([v, v - F.n * depth]))
    return to_man(hull)


def mirror_y(M):
    return M.mirror((0, 1, 0))


def save(M, path):
    t = to_tri(M)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    t.export(path)
    ok = t.is_watertight and t.body_count == 1
    return t, ok
