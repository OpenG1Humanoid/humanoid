"""Flat mounts for boards, LEDs and the speaker on the curved head panels.

Every mount sits on a local frame at a point on the panel's outer surface:
    N  the surface normal there (out of the head)
    T  horizontal along the panel
    V  = N x T (up the panel)

A board mount is:
  * a pad: solid from the outer surface down to a flat back plane, so a flat board can sit behind a curved panel;
  * a window through the panel for the part's face (display, sensor, LED matrix);
  * a pocket behind the window that locates the part (part outline + clearance);
  * two bosses either side with M2 pilots, and a separate strap (`*_strap`) that screws across the back of
    the part and holds it in. Straps work whatever the board's own hole pattern is.

`seat` (how far the part's face sits under the outer surface at the centre) is worked out from the panel's
curvature so that there is at least `bezel` mm of panel in front of the part all round.
"""
import numpy as np, trimesh
from manifold3d import Manifold, CrossSection
from common import *


class Local:
    def __init__(self, panel, F, t, z):
        o = F.to_world([t, 80.0, z])
        loc, _, tri = panel.ray.intersects_location([o], [-F.n])
        k = np.argmax(loc @ F.n)
        self.p = loc[k]
        N = panel.face_normals[tri[k]]
        if N @ F.n < 0:
            N = -N
        T = F.t - (F.t @ N) * N
        T /= np.linalg.norm(T)
        V = np.cross(N, T)
        self.N, self.T, self.V = N, T, V
        self.panel = panel

    def A(self):
        return np.c_[self.T, self.V, self.N, self.p]          # local (x=T, y=V, z=N) -> head frame

    def M(self, s):
        return s.transform(self.A())

    def depth_at(self, x, y):
        """Depth of the outer surface under the tangent plane at local (x, y)."""
        o = self.p + self.T * x + self.V * y + self.N * 30
        loc, _, _ = self.panel.ray.intersects_location([o], [-self.N])
        return float(((self.p - loc) @ self.N).min()) if len(loc) else 0.0

    def sag(self, w, h, step=1.0):
        """Largest depth of the outer surface under the tangent plane over a w x h footprint (mm, >= 0)."""
        worst = 0.0
        for x in np.arange(-w / 2, w / 2 + 1e-6, step):
            for y in np.arange(-h / 2, h / 2 + 1e-6, step):
                o = self.p + self.T * x + self.V * y + self.N * 30
                loc, _, _ = self.panel.ray.intersects_location([o], [-self.N])
                if len(loc):
                    d = ((self.p - loc) @ self.N).min()
                    worst = max(worst, d)
        return worst


def rbox(w, h, z0, z1, r=0.8):
    return rounded_rect(w, h, r).extrude(z1 - z0).translate((0, 0, z0))


def board_mount(P, E, loc, part, win, seat_min=1.2, clear=0.25, pad_margin=3.0, boss_gap=3.0,
                boss_d=6.0, strap_w=6.0, strap_t=2.0, extra_pocket=None, win_r=1.0, win_offset=(0, 0)):
    """part = (w, h, thickness) of the part behind the window; win = (w, h) of the window.
    Returns (add, cut, strap, info)."""
    pw, ph, pt = part
    sag = loc.sag(pw + 2 * clear, ph + 2 * clear)
    seat = sag + seat_min                       # depth of the part's face under the tangent point
    back = seat + pt                            # depth of the part's back
    padw, padh = pw + 2 * clear + 2 * pad_margin, ph + 2 * clear + 2 * pad_margin
    bx = pw / 2 + clear + boss_gap               # bosses either side along T
    pad = rbox(padw, padh, -back, 20.0, 2.0)
    for s in (-1, 1):
        pad = pad + Manifold.cylinder(back + 20.0, boss_d / 2, boss_d / 2, 40).translate((s * bx, 0, -back))
        pad = pad + rbox(boss_d, boss_d, -back, 20.0, 0.5).translate((s * (bx - boss_d / 4), 0, 0))
    add = loc.M(pad) ^ E
    cut = rbox(pw + 2 * clear, ph + 2 * clear, -back - 30.0, -seat, 0.5)
    if extra_pocket is not None:
        ew, eh, ez0, ez1 = extra_pocket
        cut = cut + rbox(ew, eh, -seat - ez1, -seat - ez0, 0.5)
    cut = cut + rbox(win[0], win[1], -seat - 0.5, 30.0, win_r).translate((win_offset[0], win_offset[1], 0))
    # M2 pilot as deep as the boss allows, leaving 1.2 mm of panel in front of its tip
    pl = min(5.5, min(back - loc.depth_at(s * bx, 0) - 1.2 for s in (-1, 1)))
    for s in (-1, 1):
        cut = cut + Manifold.cylinder(pl + 0.5, 0.8, 0.8, 24).translate((s * bx, 0, -back - 0.5))     # M2 pilot
    cut = loc.M(cut)
    # strap: lies on the part's back and the boss tops
    L = 2 * bx + boss_d
    strap = rbox(L, strap_w, 0.0, strap_t, 1.5)
    for s in (-1, 1):
        strap = strap - Manifold.cylinder(10, 1.1, 1.1, 24).translate((s * bx, 0, -1))
    info = dict(sag=round(sag, 2), seat=round(seat, 2), back=round(back, 2), boss_x=round(bx, 2), strap_len=round(L, 1), pilot=round(pl, 1),
                screw=f'M2x{int(min([4, 5, 6, 8], key=lambda v: abs(v - (strap_t + pl)) if v <= strap_t + pl + 0.01 else 99))}')
    return add, cut, strap, info


def led_mount(E, loc, d=3.1, boss_d=6.0, depth=4.0):
    """3 mm LED: hole through the panel and a boss behind, so the LED's flange stops `depth` under the
    outer surface and its dome comes out about flush."""
    add = loc.M(Manifold.cylinder(depth + 10, boss_d / 2, boss_d / 2, 40).translate((0, 0, -depth))) ^ E
    cut = loc.M(Manifold.cylinder(40, d / 2, d / 2, 32).translate((0, 0, -20)))
    return add, cut


def grille(loc, r_area, hole_d=1.6, pitch=2.7, z0=-30, z1=30):
    holes = None
    n = int(r_area / pitch) + 1
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            x = (i + 0.5 * (j % 2)) * pitch
            y = j * pitch * np.sqrt(3) / 2
            if x * x + y * y <= (r_area - hole_d / 2) ** 2:
                c = Manifold.cylinder(z1 - z0, hole_d / 2, hole_d / 2, 16).translate((x, y, z0))
                holes = c if holes is None else holes + c
    return loc.M(holes)
