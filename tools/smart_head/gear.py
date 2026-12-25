"""Involute spur gear outline as a manifold3d CrossSection (centred on the origin)."""
import numpy as np
from manifold3d import CrossSection


def gear2d(module, teeth, pressure_deg=20.0, backlash=0.15, root_fillet=0.0, pts_per_flank=10):
    m, z = float(module), int(teeth)
    a = np.radians(pressure_deg)
    rp = m * z / 2
    rb = rp * np.cos(a)
    ra = rp + m                    # addendum
    rf = rp - 1.25 * m             # dedendum
    # tooth thickness at the pitch circle, minus backlash
    s = np.pi * m / 2 - backlash
    inv = lambda alpha: np.tan(alpha) - alpha
    half_ang_pitch = s / (2 * rp)
    # angle of the involute at the pitch circle
    th_p = inv(np.arccos(rb / rp))
    r0 = max(rb, rf)
    rs = np.linspace(r0, ra, pts_per_flank)
    flank = []
    for r in rs:
        alpha = np.arccos(min(1.0, rb / r))
        th = inv(alpha)
        # angle of this flank point measured from the tooth centre line
        flank.append((r, half_ang_pitch + th_p - th))
    pts = []
    pitch_ang = 2 * np.pi / z
    for k in range(z):
        c = k * pitch_ang
        # root before the tooth
        left = [(r, c + ang) for r, ang in flank]           # +ang side
        right = [(r, c - ang) for r, ang in flank]          # -ang side
        rr = right                                          # from root to tip
        ll = left[::-1]                                     # tip back to root
        if rf < r0:
            pts.append((rf, c - flank[0][1]))
        pts += rr + ll
        if rf < r0:
            pts.append((rf, c + flank[0][1]))
    xy = [(r * np.cos(t), r * np.sin(t)) for r, t in pts]
    return CrossSection([np.asarray(xy, float)])


def gear_info(module, teeth):
    m, z = module, teeth
    return dict(rp=m * z / 2, ra=m * z / 2 + m, rf=m * z / 2 - 1.25 * m)


if __name__ == '__main__':
    g = gear2d(1.0, 12)
    print(g.area(), gear_info(1.0, 12))
