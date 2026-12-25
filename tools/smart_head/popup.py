"""Pop-up lights for the two front side panels (panel_0 left, panel_4 right).

A flap is cut out of the panel near its front end. It is hinged along its top edge on a horizontal axis just
behind the panel and swings OUT and UP like a visor (bottom edge first). Behind the flap is an LED block
with 4 x 5 mm LEDs in its front-facing end. The hinge axis runs along the panel (t), so that end faces the
front of the robot whether the flap is open or shut; when the flap opens, the block swings out of the head
and the LEDs light the camera's view. The LED holes are angled so the beams go straight forward (+x).

Drive: an MG92B behind the flap (further back along the panel, deeper inside) turns the flap through a pair
of 12-tooth module-1 gears: one on the servo horn (`popup_servo_gear`), one on the flap's back end. The flap
turns on two M3 screws on its axis, in two brackets on the panel.

The top edge of the opening is a cylinder round the hinge axis, so the flap's top edge turns inside the
panel with a constant gap and never hits it.

All dimensions in the panel frame (common.panel_frame): t forward along the panel, n out, z up, origin at
the panel's centroid. Panel 4 is the mirror image (y -> -y).
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, CrossSection
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from gear import gear2d, gear_info

# ---------------------------------------------------------------- layout (panel_0 frame)
TA, TB = 5.5, 25.0          # opening along t (TB is the front end)
GAP = 0.5                   # flap to panel, all round
Z_AX = 8.0                  # hinge axis height
AX_DEPTH = 4.5              # hinge axis behind the outer surface (at t = T_MID, z = Z_AX)
T_MID = 15.0
R_HINGE = 6.0               # flap's top edge: cylinder round the axis (panel edge at R_HINGE + GAP)
Z_BOT = -12.0               # bottom edge of the opening
OPEN = 90.0                 # degrees

BLOCK = dict(t0=TA + GAP + 3.5, t1=TB - GAP, depth=(3.2, 16.5), z=(-10.5, 4.0), wall=1.6, front=7.5)   # LED block behind the flap
LED = dict(d=5.2, n=4, pitch=6.3, aim=(1.0, 0.0, 0.0))  # 5 mm LEDs, flange inside; aim in head frame (+x)

GEAR = dict(m=1.0, z=12, face=(TA + GAP, TA + GAP + 3.0), mesh_deg=222.0, sector=(128.0, 330.0))   # mesh direction from flap axis
SERVO = dict(L=22.8, W=12.0, H=25.3, spline_from_end=6.0, ear_span=35.0, ear_t=2.5, ear_below_top=2.6,
             ear_hole_pitch=(27.6, 28.8), clear=0.25, long_deg=300.0)
HORN_TRIM = 5.5              # cross horn arms trimmed to this radius (the gear's hub passes the flap's rear bracket)
GEAR_HUB = dict(r=6.0, ext=2.5)  # servo gear: hub behind the teeth that holds the horn
AXLE = dict(clear_d=3.3, tap_d=2.5)
BRACKET_T = 2.4


class Popup:
    def __init__(self, panel):
        self.P = panel
        self.F = panel_frame(panel)
        so, si = outer_n(panel, self.F, T_MID, Z_AX)
        self.n_ax = so - AX_DEPTH
        self.inner_depth = so - si
        self.E = envelope(panel, self.F)
        g = gear_info(GEAR['m'], GEAR['z'])
        self.cd = 2 * g['rp']                       # 1:1 pair
        a = np.radians(GEAR['mesh_deg'])            # angle in the (n, z) plane, 0 = +n, 90 = +z
        self.servo_nz = (self.n_ax + self.cd * np.cos(a), Z_AX + self.cd * np.sin(a))

    # ---- helpers in the local frame (x = t, y = n, z = z)
    def L(self, s):
        return self.F.M(s)

    def axis_cyl(self, r, t0, t1, n=None, z=None, seg=96):
        n = self.n_ax if n is None else n
        z = Z_AX if z is None else z
        c = Manifold.cylinder(t1 - t0, r, r, seg)          # along +z
        c = c.rotate((0, 90, 0))                            # now along +x (t)
        return self.L(c.translate((t0, n, z)))

    def rot_open(self, deg):
        """4x3 transform (head frame) turning the flap about its axis by `deg` (positive = opening)."""
        F = self.F
        p = F.to_world([0, self.n_ax, Z_AX])
        R = trimesh.transformations.rotation_matrix(np.radians(deg), F.t, p)
        return R[:3, :]

    # ---- the opening
    def cut_region(self, grow):
        """Region removed from the panel (grow = GAP) / kept for the flap (grow = 0, shrunk ends)."""
        t0, t1 = (TA, TB) if grow else (TA + GAP, TB - GAP)
        zb = Z_BOT if grow else Z_BOT + GAP
        below = self.L(box(t0, t1, -60, 60, zb, Z_AX))
        hinge = self.axis_cyl(R_HINGE + (GAP if grow else 0.0), t0, t1)
        top = self.L(box(t0, t1, -60, 60, Z_AX, Z_AX + 40)) ^ hinge
        return below + top

    def flap(self):
        P = to_man(self.P)
        return P ^ self.cut_region(False)

    def under_skin(self, d0, d1):
        """Layer from d0 to d1 mm under the panel's outer surface (d measured along the panel's n)."""
        A = self.E.translate(tuple(-self.F.n * d0)) if d0 > 0 else self.E
        return A - self.E.translate(tuple(-self.F.n * d1))

    def led_block(self):
        b = BLOCK
        blk = self.L(box(b['t0'], b['t1'], -60, 60, b['z'][0], b['z'][1])) ^ self.under_skin(0.0, b['depth'][1]) ^ self.cut_region(False)
        w = b['wall']
        cav = self.L(box(b['t0'] + w, b['t1'] - b['front'], -60, 60, b['z'][0] + w, b['z'][1] - w)) ^ self.under_skin(b['depth'][0] + w, b['depth'][1] + 10)
        return blk - cav

    def led_dir_closed(self):
        R = self.rot_open(-OPEN)[:, :3]
        d = np.asarray(LED['aim'], float)
        return R @ (d / np.linalg.norm(d))

    def led_holes(self):
        """4 holes through the block's front wall (t = TB - GAP) along the closed-state direction that becomes
        LED['aim'] when the flap is open. The LED goes in from the cavity behind, dome first; its flange
        stops against the wall, and the dome ends about flush with the front face."""
        F = self.F
        b = BLOCK
        d = self.led_dir_closed()
        z_c = 0.5 * sum(b['z'])
        so = outer_n(self.P, F, b['t1'], z_c)[0]
        n_c = so - 10.0
        cut = None
        for dn in (-0.5, 0.5):
            for dz in (-0.5, 0.5):
                p_face = F.to_world([b['t1'] + 1.0, n_c + dn * LED['pitch'], z_c + dz * LED['pitch']])
                h = self.hole_along(p_face, d, LED['d'] / 2, b['front'] / abs(d @ F.t) + 2.5)
                cut = h if cut is None else cut + h
        return cut

    def hole_along(self, p_end, d, r, length, back=False):
        """Cylinder of radius r ending at p_end, running back along -d for `length` (back=True: starting
        at p_end and running along -d)."""
        c = Manifold.cylinder(length, r, r, 48)            # z from 0..length
        z = np.array([0, 0, 1.0]); d = d / np.linalg.norm(d)
        v = np.cross(z, d); s = np.linalg.norm(v); cth = z @ d
        if s < 1e-9:
            R = np.eye(3) if cth > 0 else np.diag([1, -1, -1.0])
        else:
            vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            R = np.eye(3) + vx + vx @ vx * ((1 - cth) / s ** 2)
        start = p_end - d * length
        A = np.c_[R, start]
        return c.transform(A)

    def pod_gear(self):
        g = gear2d(GEAR['m'], GEAR['z'])
        t0, t1 = GEAR['face']
        solid = g.extrude(t1 - t0)                                # z = 0..w, gear in xy
        # local: gear plane is (n, z); extrusion along t
        A = np.array([[0, 0, 1, t0], [1, 0, 0, self.n_ax], [0, 1, 0, Z_AX]], float)
        return self.L(solid.transform(A))

    def cheeks(self):
        """Two end plates round the axis, joining the flap and block to the axle screws."""
        r = 5.0
        out = []
        rear = self.axis_cyl(r, TA + GAP, TA + GAP + 3.0)          # the gear end: disk only (the gear is beside it)
        t0, t1 = TB - GAP - 3.0, TB - GAP
        disk = self.axis_cyl(r, t0, t1)
        web = self.L(box(t0, t1, self.n_ax - 9.0, self.n_ax + 30.0, BLOCK['z'][0], Z_AX)) ^ self.E
        return rear + disk + (web ^ self.cut_region(False))

    def wedge(self, a0, a1, t0, t1, r=40.0):
        """Sector of the (n, z) plane round the hinge axis, from angle a0 to a1 (deg, 0 = +n, 90 = +z)."""
        ang = np.radians(np.linspace(a0, a1, 64))
        pts = np.vstack([[0, 0], np.c_[r * np.cos(ang), r * np.sin(ang)]])
        cs = CrossSection([pts])
        A = np.array([[0, 0, 1, t0], [1, 0, 0, self.n_ax], [0, 1, 0, Z_AX]], float)
        return self.L(cs.extrude(t1 - t0).transform(A))

    def pod(self):
        P = self.flap() + self.led_block() + self.cheeks()
        t0, t1 = GEAR['face']
        gear = self.pod_gear() ^ self.E ^ self.wedge(*GEAR['sector'], t0 - 0.1, t1 + 0.1)
        P = (P + gear) ^ self.E
        # axle holes (tapped for the M3 screws), wire hole near the axis at the servo end
        P = P - self.axis_cyl(AXLE['tap_d'] / 2, TA - 1, TA + GAP + 9.0)
        P = P - self.axis_cyl(AXLE['tap_d'] / 2, TB - GAP - 9.0, TB + 1)
        P = P - self.led_holes()
        return P

    # ---- servo, gear on the horn, brackets
    def servo_frame(self):
        """Servo body as a solid (head frame), spline along +t, case top at t = case_top."""
        s = SERVO
        n0, z0 = self.servo_nz
        case_top = GEAR['face'][0] - GEAR_HUB['ext'] - 2.5 - 0.3        # gear hub, then the horn boss, then the case top
        a = np.radians(s['long_deg'])
        u = np.array([np.cos(a), np.sin(a)])         # long axis direction in (n, z), from spline to far end
        w = np.array([-u[1], u[0]])
        return case_top, (n0, z0), u, w

    def servo_phase(self):
        """Turn of the servo gear (deg, in its own plane) that puts its teeth in the middle of the flap gear's
        gaps along the mesh line."""
        if getattr(self, '_phase', None) is not None:
            return self._phase
        a = np.radians(GEAR['mesh_deg'])
        c = (self.cd * np.cos(a), self.cd * np.sin(a))
        g0 = gear2d(GEAR['m'], GEAR['z'])
        step = 0.25
        ok = []
        for k in range(int(360 / GEAR['z'] / step)):
            b = k * step
            ok.append((g0 ^ gear2d(GEAR['m'], GEAR['z']).rotate(b).translate(c)).area() < 1e-6)
        ok = np.array(ok)
        # longest run of clear angles (circular)
        n = len(ok); best = (0, 0); i = 0
        dbl = np.r_[ok, ok]
        while i < n:
            if dbl[i]:
                j = i
                while j < i + n and dbl[j]:
                    j += 1
                if j - i > best[1] - best[0]:
                    best = (i, j)
                i = j
            else:
                i += 1
        self._phase = step * 0.5 * (best[0] + best[1] - 1)
        return self._phase

    def servo_body(self, clear=0.0):
        s = SERVO
        case_top, (n0, z0), u, w = self.servo_frame()
        cs = CrossSection.square((s['L'] + 2 * clear, s['W'] + 2 * clear)).translate((-s['spline_from_end'] - clear, -s['W'] / 2 - clear))
        body = cs.extrude(s['H'])                     # local (u, w, -t)
        ears = CrossSection.square((s['ear_span'] + 2 * clear, s['W'] + 2 * clear)).translate(
            (-s['spline_from_end'] + s['L'] / 2 - s['ear_span'] / 2 - clear, -s['W'] / 2 - clear)).extrude(s['ear_t'] + 2 * clear).translate((0, 0, s['ear_below_top'] - clear))
        sv = body + ears
        # map (u, w, h) -> local (t = case_top - h, n = n0 + u*u_n + w*w_n, z = z0 + u*u_z + w*w_z)
        A = np.array([[0, 0, -1, case_top], [u[0], w[0], 0, n0], [u[1], w[1], 0, z0]], float)
        return self.L(sv.transform(A))

    def servo_dir_in(self):
        """Unit vector (head frame) the servo slides along to go home: +w of its cross-section."""
        _, _, u, w = self.servo_frame()
        return self.F.n * w[0] + self.F.z * w[1]

    def servo_path(self, clear=0.0, travel=30.0, step=1.5):
        """Space the servo (case + ears) sweeps sliding in sideways, the last `travel` mm."""
        b = self.servo_body(clear)
        d = self.servo_dir_in()
        return Manifold.batch_hull([b, b.translate(tuple(-d * travel))])      # (a slight over-estimate: hull)

    def servo_gear(self):
        """Gear on the servo horn: 12T m1 teeth (in line with the flap's gear) on a Ø12 hub that reaches
        GEAR_HUB['ext'] towards the servo. The micro cross horn (arms trimmed to HORN_TRIM) sits 2.2 mm deep
        in the hub's back face; a Ø4.6 hole through the middle lets the horn screw in after the gear is glued on."""
        g = gear2d(GEAR['m'], GEAR['z']).rotate(self.servo_phase())
        t0, t1 = GEAR['face']
        n0, z0 = self.servo_nz
        e = GEAR_HUB['ext']
        solid = g.extrude(t1 - t0).translate((0, 0, e)) + Manifold.cylinder(e, GEAR_HUB['r'], GEAR_HUB['r'], 64) + Manifold.cylinder(1.0, 4.6, 4.6, 48).translate((0, 0, e - 0.5))
        hub = CrossSection.circle(4.1, 48)
        arm = CrossSection.square((2 * HORN_TRIM, 6.2)).translate((-HORN_TRIM, -3.1))
        pocket = (hub + arm + arm.rotate(90)).extrude(2.2).translate((0, 0, -0.01))
        solid = solid - pocket - Manifold.cylinder(20, 2.3, 2.3, 32).translate((0, 0, -1))      # horn screw goes in through the gear
        A = np.array([[0, 0, 1, t0 - e], [1, 0, 0, n0], [0, 1, 0, z0]], float)
        return self.L(solid.transform(A))

    def brackets(self):
        """Two axle brackets (rear one between the gears and the servo, front one past the flap) and the
        servo's ear plate. Each is a plate across t, fused to the panel's inside."""
        F = self.F
        P = to_man(self.P)
        parts = []
        # axle brackets: ring round the axis + web to the panel above and below the opening
        for t0, t1 in ((TA - GAP - BRACKET_T, TA - GAP), (TB + GAP, TB + GAP + BRACKET_T)):
            ring = self.axis_cyl(5.0, t0, t1)
            web = self.L(box(t0, t1, self.n_ax - 2.0, self.n_ax + 40, Z_AX - 3.0, Z_AX + 9.0)) ^ self.E
            br = ((ring + web) ^ self.E) - self.axis_cyl(AXLE['clear_d'] / 2, t0 - 1, t1 + 1)
            parts.append(br)
        # servo ear plate
        s = SERVO
        case_top, (n0, z0), u, w = self.servo_frame()
        t1 = case_top - s['ear_below_top'] - s['ear_t'] - 0.1
        t0 = t1 - 4.0
        c_u = -s['spline_from_end'] + s['L'] / 2            # case centre along u
        plate2d = CrossSection.square((s['ear_span'] + 12, s['W'] + 16)).translate((c_u - (s['ear_span'] + 12) / 2, -(s['W'] + 16) / 2))
        # U-slot: the case's hole runs out of the plate on the -w side, so the servo (with its gear already on)
        # slides in sideways, towards the flap's gear, after the flap is fitted
        hole2d = CrossSection.square((s['L'] + 0.5, s['W'] + 0.5 + 40.0)).translate((-s['spline_from_end'] - 0.25, -(s['W'] + 0.5) / 2 - 40.0))
        plate = plate2d.extrude(t1 - t0)
        cut = hole2d.extrude(t1 - t0 + 2).translate((0, 0, -1))
        p0, p1 = s['ear_hole_pitch']
        for sgn in (-1, 1):
            # slotted pilots for M2 self-tappers through the ears (the hole pitch varies by servo)
            a0, a1 = sorted((c_u + sgn * p0 / 2, c_u + sgn * p1 / 2))
            sl = slot2d(a1 - a0 + 1.6, 1.6).translate((0.5 * (a0 + a1), 0))
            cut = cut + sl.extrude(t1 - t0 + 2).translate((0, 0, -1))
        A = np.array([[0, 0, 1, t0], [u[0], w[0], 0, n0], [u[1], w[1], 0, z0]], float)
        Aw = np.c_[self.F.R, self.F.o]
        plate_w = self.L(plate.transform(A))
        # bulkhead: the plate carried out to the panel (along n), so it is held along a whole edge
        wall = Manifold.batch_hull([plate_w, plate_w.translate(tuple(self.F.n * 20.0))]) ^ self.E
        wall = wall - self.L(cut.transform(A)) - self.servo_path(clear=0.3)
        parts.append(wall)
        return parts

    def hull_to_panel(self, part):
        """Convex hull of a part and its footprint on the panel (for webs)."""
        v = to_tri(part).vertices
        ps = []
        for p in v[::max(1, len(v) // 60)]:
            q = self.F.to_local(p)
            r = outer_n(self.P, self.F, q[0], q[2])
            if r is not None:
                ps.append(self.F.to_world([q[0], r[0], q[2]]))
        return to_man(trimesh.convex.convex_hull(np.vstack([v, np.array(ps)])))

    def panel(self):
        P = to_man(self.P) - self.cut_region(True)
        for b in self.brackets():
            P = P + b
        return P


def check(pp, frame_mesh=None, steps=19):
    pod = pp.pod(); pan = pp.panel(); sg = pp.servo_gear(); sv = pp.servo_body()
    fr = to_man(frame_mesh) if frame_mesh is not None else None
    worst = []
    for k in range(steps):
        a = OPEN * k / (steps - 1)
        A = pp.rot_open(a)
        pa = pod.transform(A)
        g_turn = pp.servo_gear_turn(-a) if hasattr(pp, 'servo_gear_turn') else sg
        row = dict(angle=round(a, 1), panel=round((pa ^ pan).volume(), 2), servo=round((pa ^ sv).volume(), 2))
        if fr is not None:
            row['frame'] = round((pa ^ fr).volume(), 2)
        worst.append(row)
    return worst


if __name__ == '__main__':
    P = trimesh.load(os.path.join(HEAD, 'panel_0_mm.stl'))
    pp = Popup(P)
    print('axis n', round(pp.n_ax, 2), 'servo axis (n,z)', np.round(pp.servo_nz, 2), 'led dir closed', np.round(pp.F.to_local(pp.F.o + pp.led_dir_closed()) , 3))
    pod = pp.pod(); print('pod', pod.volume(), pod.decompose().__len__() if hasattr(pod, 'decompose') else '')


def _servo_gear_turn(self, deg):
    n0, z0 = self.servo_nz
    p = self.F.to_world([0, n0, z0])
    R = trimesh.transformations.rotation_matrix(np.radians(deg), self.F.t, p)
    return self.servo_gear().transform(R[:3, :])


Popup.servo_gear_turn = _servo_gear_turn
