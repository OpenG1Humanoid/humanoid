"""ESC bay in the stomach: a drawer for up to 14 B-G431B-ESC1 boards, an 80 mm fan in the back panel,
hex vents in the front panel, and room for the motor cables through the bottom plate.

Edits (exact mesh booleans on the parts in STL/torso_frame, nothing else on them changes):
  back_panel    80 mm fan seat on the inside (tilted to lie flat on the panel), hex guard, 4 screw holes
  front_panel   hex vent grid right in front of the boards
  bottom_plate  the two Ø14 side cable holes become 14 x 40 mm slots
  compute_tray  round window over the fan, and 4 screw posts for a Jetson Nano developer kit (ports up)
  driver_tray   shortened to z 125.5-198 so the drawer and its USB plugs fit under it; new lower bolt holes
New part:
  esc_tray      floor + 4 fins; slides in between the front posts and screws to their front faces

Run once only:  python esc_bay.py <STL/torso_frame> <out_dir>
Needs numpy, trimesh, manifold3d. All sizes in mm, torso frame (x forward, y left, z up).
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh, CrossSection, OpType

# --- board (ST UM2516 rev 4, fig. 8: 41 x 30 with daughterboard, ESC part 17.75) ---
BL, BW, ESCW = 41.0, 30.0, 17.75
PCB, FOAM, POT = 1.6, 3.0, 5.0       # PCB; foam pad behind it; tallest part (the blue pot)
# --- drawer ---
Z0, FLOOR = 50.0, 3.0                # floor underside, thickness
FIN = 2.4
BZ = Z0 + FLOOR + 3.0                # bottom (motor-wire) end of the boards
FRONT_X, REAR_X = 31.0, -3.0         # rear edge of the front and rear boards
FX0, FX1 = -5.0, 62.0                # fins
HALF = 41.5                          # half width; the posts are at 42
SINGLE = -HALF                       # left fin (boards on one side only)
DOUBLES = (-17.83, 5.83, 29.50)      # right-hand (-y) face of the other three fins
EAR_X = (54.0, 58.0); EAR_Y = 61.0; EAR_Z = 98.0; EAR_BOLTS = (70.0, 90.0)
# --- fan / vents ---
FAN, FAN_HOLES, FAN_Z = 80.0, 71.5, 82.0
FAN_BORE, PAD = 76.0, 1.2
HEX, WEB = 8.0, 1.6                  # hex hole across flats, web between holes
VENT = (-43.0, 43.0, 51.0, 109.0)    # front vent area y0 y1 z0 z1
# --- Jetson Nano developer kit: 100 x 80 board, holes measured from the corner by the DC jack, y from the port edge
JET = (100.0, 80.0); JET_HOLES = [(4, 17), (4, 75), (90, 17), (90, 75)]
JET_TOP, JET_Y = 198.0, 42.0         # port edge (z) and the DC jack end (y); keeps the plugs between the top rails
JET_POST, JET_PILOT = 8.0, 2.1       # post height; hole for an M2.5 screw to cut its own thread
FRONT_FACE = -25.0                   # front face of the compute tray


def man(m): return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
def tri(M):
    g = M.to_mesh(); t = trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)
    t.merge_vertices(); return t
def box(x0, x1, y0, y1, z0, z1): return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))
def cyl_x(x0, x1, y, z, d, d2=None, n=64):
    return Manifold.cylinder(x1 - x0, d / 2, (d2 or d) / 2, n).rotate((0, 90, 0)).translate((x0, y, z))
def prism_y(pts, y0, y1):
    """polygon in (x, z) extruded along y"""
    a = np.array(pts, float); a = a if CrossSection([a]).area() > 0 else a[::-1]
    return CrossSection([a]).extrude(y1 - y0).rotate((90, 0, 0)).translate((0, y1, 0))
def slot_z(cx, cy, lx, w, z0, z1):
    c = Manifold.cylinder(z1 - z0, w / 2, w / 2, 48); d = (lx - w) / 2
    return Manifold.batch_hull([c.translate((cx - d, cy, z0)), c.translate((cx + d, cy, z0))])

def hexes(shape, x0, x1, cz):
    """hex holes along x, points up/down so they print without support, trimmed to `shape` (a solid along x)"""
    p, r = HEX + WEB, HEX / np.sqrt(3); out = []
    c = Manifold.cylinder(x1 - x0, r, r, 6).rotate((0, 90, 0)); full = c.volume()
    for j in range(-12, 13):
        for i in range(-12, 13):
            h = c.translate((x0, (i + (j % 2) / 2) * p, cz + j * p * np.sqrt(3) / 2)) ^ shape
            if h.volume() > .3 * full: out.append(h)                 # no slivers
    u = Manifold.batch_boolean(out, OpType.Add); return u, len(out), u.volume() / (x1 - x0) / 100


def esc_tray():
    M = box(FX0, FX1, -HALF, HALF, Z0, Z0 + FLOOR)
    faces = []                                              # (y of fin face, direction the board faces)
    fins = [(SINGLE, (1,))] + [(y, (-1, 1)) for y in DOUBLES]
    top = BZ + BL + 1
    cuts = []
    for y, sides in fins:
        M += box(FX0, FX1, y, y + FIN, Z0, top)
        for s in sides:
            f = y + FIN if s > 0 else y
            faces.append((f, s))
            # 45 deg fillet along the bottom of the fin
            c = 1.5; e = f - s * .05
            w = CrossSection([np.array([[0, 0], [c, 0], [0, c]], float)]).extrude(FX1 - FX0)      # local x->y, y->z, z->x
            T = np.array([[0, 0, 1, FX0], [s, 0, 0, e], [0, 1, 0, Z0 + FLOOR - .05]], float)
            if s < 0: w = w.mirror((0, 0, 1)).translate((0, 0, FX1 - FX0))
            M += w.transform(T)
        for z in (BZ + 11.5, BZ + 29.0):                     # zip ties (2.5 mm): notch each end, shared hole between
            cuts += [box(FX1 - 1.2, FX1 + 1, y - 1, y + FIN + 1, z - 2, z + 2), box(FX0 - 1, FX0 + 1.0, y - 1, y + FIN + 1, z - 2, z + 2),
                     box(27.3, 30.7, y - 1, y + FIN + 1, z - 3, z + 3)]
        for bx in (REAR_X, FRONT_X):                         # air window behind each board, pointed top
            a, b, z = bx + 7, bx + 23, BZ + 14.5
            cuts.append(prism_y([(a, z), (b, z), (b, z + 6), (b - 5, z + 11), (a + 5, z + 11), (a, z + 6)], y - 1, y + FIN + 1))
    for f, s in faces:
        for bx in (REAR_X, FRONT_X):
            # which end of the board is the daughterboard: rear on +y faces, front on -y faces (USB up, MOSFETs outwards)
            d = (bx, bx + 8) if s > 0 else (bx + BW - 8, bx + BW)
            y0, y1 = sorted((f - s * .05, f + s * (FOAM + PCB + .6)))
            M += box(d[0], d[1], y0, y1, Z0 + FLOOR - .05, BZ)       # ledge under the daughterboard
            e = (bx + BW - 18.5, bx + BW + .5) if s > 0 else (bx - .5, bx + 18.5)
            y0, y1 = sorted((f + s * 1.6, f + s * 10.6))
            y0, y1 = max(y0, -HALF + 2), min(y1, HALF - 2)
            cuts.append(slot_z((e[0] + e[1]) / 2, (y0 + y1) / 2, e[1] - e[0], y1 - y0, Z0 - 1, Z0 + FLOOR + 1))
    for sy in (-1, 1):                                       # ears on the front faces of the front posts
        y0, y1 = sorted((sy * (HALF - FIN), sy * EAR_Y))
        e = box(*EAR_X, y0, y1, Z0, EAR_Z)                   # its lower outside corner is cut at 45 deg, clear of the
        # front panel's screw posts at z 50
        c = CrossSection([np.array([[HALF, Z0 - 1], [EAR_Y + 2, Z0 - 1], [EAR_Y + 2, Z0 + EAR_Y + 2 - HALF], [HALF, Z0]], float)]).extrude(20)
        c = c.transform(np.array([[0, 0, 1, 46], [1, 0, 0, 0], [0, 1, 0, 0]], float))
        M += e - (c if sy > 0 else c.mirror((0, 1, 0)))
        w0, w1 = sorted((sy * (HALF - FIN), sy * HALF))
        M += prism_y([(43, Z0), (EAR_X[1], Z0), (EAR_X[1], EAR_Z), (EAR_X[0], EAR_Z), (47, EAR_Z - 20), (43, EAR_Z - 28)], w0, w1)
        for z in EAR_BOLTS: cuts.append(cyl_x(50, 62, sy * 52, z, 5.5))
    for c in cuts: M -= c
    return M


def fan_frame(back):
    """plane through the inner surface of the back panel behind the fan"""
    P = []
    for y in np.linspace(-39, 39, 14):
        for z in np.linspace(FAN_Z - 39, FAN_Z + 39, 14):
            h = back.ray.intersects_location([[0, y, z]], [[-1, 0, 0]])[0][:, 0]; P.append((y, z, h.max(), h.min()))
    P = np.array(P); A = np.c_[P[:, 1] - FAN_Z, np.ones(len(P))]
    k, c = np.linalg.lstsq(A, P[:, 2], rcond=None)[0]
    dev = P[:, 2] - A @ (k, c)
    skin = (P[:, 2] - P[:, 3]).min()
    return k, c, dev.max(), dev.min(), skin


def build(src, out):
    L = lambda n: trimesh.load(os.path.join(src, n + '.stl'))
    back, front, bottom, comp, drv = map(L, ('back_panel', 'front_panel', 'bottom_plate', 'compute_tray', 'driver_tray'))
    R = {}
    # back panel: local frame w = into the torso, on the fitted plane
    k, c, hi, lo, skin = fan_frame(back)
    ang = np.degrees(np.arctan(k)); print(f'fan seat: tilt {ang:.2f} deg, panel within {lo:.2f}..{hi:.2f} of flat, skin {skin:.2f}')
    put = lambda M: M.rotate((0, ang, 0)).translate((c, 0, FAN_Z))
    seat = hi + PAD                                                      # fan face, above the panel's inner surface
    h = FAN / 2 + .5
    c4 = [Manifold.cylinder(6, 4, 4, 48).translate((0, 0, 0))]
    sq = Manifold.batch_hull([Manifold.cylinder(seat + 1.5, 4, 4, 48).rotate((0, 90, 0)).translate((-1.5, a, b)) for a in (-h + 4, h - 4) for b in (-h + 4, h - 4)])
    pad = sq - cyl_x(-5, 10, 0, 0, FAN_BORE, n=128)
    B = man(back) + put(pad)
    hx, n, ar = hexes(cyl_x(-20, 10, 0, 0, FAN_BORE, n=128), -12, 0.6, 0)
    print(f'fan guard: {n} holes, {ar:.1f} cm2 open')
    B -= put(hx)
    for a in (-1, 1):
        for b in (-1, 1):
            y, z = a * FAN_HOLES / 2, b * FAN_HOLES / 2
            B -= put(cyl_x(-12, 12, y, z, 4.6)); B -= put(cyl_x(-skin - 1.0, -skin + 2.0, y, z, 10.6, 4.6))   # countersink from outside
    R['back_panel'] = B
    # front vents
    y0, y1, z0, z1 = VENT; r = 14
    rr = Manifold.batch_hull([cyl_x(50, 95, y, z, 2 * r) for y in (y0 + r, y1 - r) for z in (z0 + r, z1 - r)])
    hx, n, ar = hexes(rr, 55, 90, (z0 + z1) / 2); print(f'front vents: {n} holes, {ar:.1f} cm2 open')
    R['front_panel'] = man(front) - hx
    Bp = man(bottom)
    for s in (-1, 1): Bp -= slot_z(4, s * 48, 40, 14, 25, 40)
    R['bottom_plate'] = Bp
    C = man(comp)                                                          # lower strap slots filled: they'd cut into the window's edge
    for z in (98, 112):
        for a in (-1, 1): C += box(FRONT_FACE - 4, FRONT_FACE, *sorted((a * 17, a * 39)), z - 2, z + 2)
    C -= cyl_x(-35, -20, 0, FAN_Z, FAN_BORE + 2, n=128)
    for x, y in JET_HOLES:
        py, pz = JET_Y - x, JET_TOP - y
        C += cyl_x(FRONT_FACE - 3, FRONT_FACE + JET_POST, py, pz, 7.0)
        C -= cyl_x(FRONT_FACE - 2.5, FRONT_FACE + JET_POST + 1, py, pz, JET_PILOT)
    R['compute_tray'] = C
    D = man(drv) ^ box(0, 60, -100, 100, 125.5, 300)
    for s in (-1, 1): D -= cyl_x(20, 50, s * 52, 133, 5.5)
    R['driver_tray'] = D
    R['esc_tray'] = esc_tray()
    os.makedirs(os.path.join(out, 'print'), exist_ok=True)
    for n, M in R.items():
        t = tri(M); bad = not t.is_watertight or t.body_count != 1
        t.export(os.path.join(out, n + '.stl'))
        if n == 'esc_tray': Q, p = np.eye(3), -np.array([(FX0 + FX1) / 2, 0, Z0])
        else:
            a, b = (trimesh.load(os.path.join(src, q, n + '.stl'), process=False).triangles.reshape(-1, 3) for q in ('', 'print'))
            U, S, V = np.linalg.svd((a - a.mean(0)).T @ (b - b.mean(0))); Q = V.T @ U.T
            assert np.linalg.det(Q) > 0; p = b.mean(0) - Q @ a.mean(0)
        q = t.copy(); q.vertices = t.vertices @ Q.T + p; q.vertices[:, 2] -= q.bounds[0, 2]; q.export(os.path.join(out, 'print', n + '.stl'))
        print(f'{n:13s} {"CHECK" if bad else "ok"}  bodies {t.body_count}  {t.volume / 1000:.1f} cm3  size {np.ptp(q.bounds, axis=0).round(1)}')
    return R

if __name__ == '__main__':
    if len(sys.argv) != 3: sys.exit(__doc__)
    build(sys.argv[1], sys.argv[2])
