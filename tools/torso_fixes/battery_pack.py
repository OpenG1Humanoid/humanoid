"""Clip-on battery backpack for the OpenG1 torso, and the two rails it hangs on.

The rails go on the four M5 bolts that already hold the back panel to the rear 2020 posts (y +-52, z 50 and 180), so
nothing on the torso has to be reprinted. The pack drops 10 mm onto four hooks and two side clips lock it.

  python battery_pack.py <STL/torso_frame> <out_dir>        # out_dir/ in the torso frame, out_dir/print/ ready to print

It also writes a back_panel with a 16 mm cable hole (or drill it: on the centre line, z 138).
Needs numpy, trimesh, manifold3d, rtree. Sizes in mm, torso frame (x forward, y left, z up).
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh, CrossSection, OpType, JoinType

# --- what goes in it ---
BATT = (158.0, 51.0, 57.0)           # biggest 6S pack that fits, two side by side: length, width, depth
BMS = (154.0, 107.0, 17.6)           # JK-B1A8S10P
RIB = 1.4
# --- where the pack sits ---
FRONT, SPLIT, REAR = -82.0, -147.0, -172.0   # front face, body/cover joint, back face
HW, Z0, Z1 = 69.0, 84.0, 294.0       # half width, bottom, top
WALL = 3.0
SHELF = (126.0, 129.0)               # floor under the batteries; the wiring bay is below it
IN_Y = 53.0                          # half width of the battery space
# --- hooks: 4 on the rails, windows in the pack ---
HOOKS = (108.0, 196.0)               # underside of each hook
ARM, LIP, DROP = 8.0, 9.0, 10.0      # hook arm height, lip height, how far the pack drops
HY, HWALL = (55.0, 65.0), 5.0        # hook across, wall it holds
RY, RZ = (45.0, 65.0), (40.0, 214.0) # rail
RBACK = FRONT + 0.2
BOLTS, BOLT_Y, SEAT = (50.0, 180.0), 52.0, -73.5     # existing panel bolts; head seat for M5x30
# --- clips ---
CZ = 183.0                           # top of the barb
RELIEF_Y, RIDGE = 62.2, (183.4, 187.6)
FOOT = (124.0, 148.0); FX = (-122.0, -67.5); FINX = (-80.5, -67.5)
CSCREWS = [(-103.0, 129.5), (-103.0, 142.5), (-116.0, 136.0)]
# --- LED bars: 8-LED sticks (51.1 x 10.2) behind the 45 deg edges ---
STICK, LED_PITCH, LED_Z = (51.1, 10.3, 3.2), 51.1 / 8, 173.0
INSERT = 4.0                         # M3 heat-set insert hole
COVER_SCREWS = [(60.0, 98.0), (60.0, 221.0)]
BMS_Z = (106.5, 260.5); BMS_CLIPS = [(60.5, 134.0), (60.5, 209.0)]
HANDLE_X, HANDLE_YS, HANDLE_H = -114.0, (40.5, 50.5), 24.0
CABLE = (0.0, 138.0, 16.0)           # hole in the back panel: y, z, diameter
SWITCH = (-114.0, 105.0, 16.2)


def man(m): return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
def tri(M):
    g = M.to_mesh(); t = trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)
    t.merge_vertices(); return t
def add(L): return Manifold.batch_boolean(L, OpType.Add)
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))
def cyl(axis, a0, a1, p, q, d, d2=None, n=64):
    """cylinder along an axis from a0 to a1; p, q are the other two coordinates in x, y, z order"""
    a0, a1, d, d2 = (a0, a1, d, d2 or d) if a1 > a0 else (a1, a0, d2 or d, d)
    c = Manifold.cylinder(a1 - a0, d / 2, d2 / 2, n)
    if axis == 'x': return c.rotate((0, 90, 0)).translate((a0, p, q))
    if axis == 'y': return c.rotate((-90, 0, 0)).translate((p, a0, q))
    return c.translate((p, q, a0))
def cs(pts):
    a = np.array(pts, float); return CrossSection([a if CrossSection([a]).area() > 0 else a[::-1]])
def ex_x(C, x0, x1):
    """(y, z) section extruded along x"""
    return C.extrude(x1 - x0).transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]], float))
def ex_y(C, y0, y1):
    """(x, z) section extruded along y"""
    return C.extrude(y1 - y0).transform(np.array([[1, 0, 0, 0], [0, 0, -1, y1], [0, 1, 0, 0]], float))
def mir(M): return M.mirror((0, 1, 0))
def both(M): return M + mir(M)
def slot(x0, x1, y0, y1, z0, z1, r):
    """rounded slot through z"""
    return Manifold.batch_hull([cyl('z', z0, z1, x, y, 2 * r, n=32) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)])


def outline(side=0.0, top=0.0, bot=0.0):
    """the pack seen from behind, pulled in at the sides / top / bottom"""
    w = HW - side; t = Z1 - top; b = Z0 + bot
    k = (HW - 58) / 50.0                                                  # taper above z 240
    wt = w - k * (t - 4 - 240)
    r = [(w - 9, b), (w, b + 9), (w, 240), (wt, t - 4), (wt - 4, t)]
    return cs([(y, z) for y, z in r] + [(-y, z) for y, z in r[::-1]])
def layers(L):
    return Manifold.batch_hull([ex_x(C, x, x + .01) for x, C in L])


def back_surface(panel):
    """solid covering everything in front of a smooth fit to the back of the panel, 0.25 mm clear of it"""
    P = []
    for y in np.linspace(RY[0], RY[1], 11):
        for z in np.linspace(RZ[0], RZ[1], 59):
            if any((y - BOLT_Y) ** 2 + (z - b) ** 2 < 7.5 ** 2 for b in BOLTS): continue
            h = panel.ray.intersects_location([[-300, y, z]], [[1, 0, 0]])[0]
            if len(h): P.append((y, z, h[:, 0].min()))
    P = np.array(P); Y, Z = (P[:, 0] - 55) / 10, (P[:, 1] - 127) / 87
    B = lambda Y, Z: np.stack([Y ** i * Z ** j for i in range(4) for j in range(6)], -1)
    c = np.linalg.lstsq(B(Y, Z), P[:, 2], rcond=None)[0]; e = P[:, 2] - B(Y, Z) @ c
    off = .25 - e.min(); print(f'rail seat: panel within {e.min():.2f}..{e.max():.2f} of the fit')
    ys, zs = np.linspace(RY[0] - 2, RY[1] + 2, 25), np.linspace(RZ[0] - 2, RZ[1] + 2, 90)
    G = np.array([[(B((y - 55) / 10, (z - 127) / 87) @ c) - off for z in zs] for y in ys])
    n, m = G.shape; V = [(G[i, j], ys[i], zs[j]) for i in range(n) for j in range(m)] + [(0, ys[i], zs[j]) for i in range(n) for j in range(m)]
    I = lambda i, j, s: s * n * m + i * m + j; F = []
    for i in range(n - 1):
        for j in range(m - 1):
            a, b, c_, d = I(i, j, 0), I(i + 1, j, 0), I(i + 1, j + 1, 0), I(i, j + 1, 0); F += [(a, c_, b), (a, d, c_)]
            a, b, c_, d = I(i, j, 1), I(i + 1, j, 1), I(i + 1, j + 1, 1), I(i, j + 1, 1); F += [(a, b, c_), (a, c_, d)]
    E = [((i, 0), (i + 1, 0)) for i in range(n - 1)] + [((n - 1, j), (n - 1, j + 1)) for j in range(m - 1)] + \
        [((i, m - 1), (i - 1, m - 1)) for i in range(n - 1, 0, -1)] + [((0, j), (0, j - 1)) for j in range(m - 1, 0, -1)]
    for (p, q) in E: a, b, c_, d = I(*p, 0), I(*q, 0), I(*q, 1), I(*p, 1); F += [(a, b, c_), (a, c_, d)]
    t = trimesh.Trimesh(V, F, process=False); t.fix_normals(); assert t.is_watertight; return man(t)


def rail(front):
    """left rail (y +)"""
    M = box(RBACK, -40, *RY, *RZ) - front
    M -= box(-90, -50, RELIEF_Y, RY[1] + 1, CZ - 7, RIDGE[0])                             # the barb sits in here
    M -= ex_x(cs([(RY[1] + 1, RIDGE[1] - 3.8), (RY[1], RIDGE[1] - 2.8), (RELIEF_Y, RIDGE[1]), (RELIEF_Y, 195.5), (RY[1] + 1, 195.5)]), -90, -50)
    for h in HOOKS:
        g = RBACK - HWALL - .45
        M += ex_y(cs([(RBACK + 1, h), (g - 6.2 + 2, h), (g - 6.2, h + 2), (g - 6.2, h + ARM + LIP - 3.5), (g - 6.2 + 2, h + ARM + LIP),
                      (g - 1.6, h + ARM + LIP), (g, h + ARM + 3), (g, h + ARM), (RBACK + 1, h + ARM)]), *HY)
    for z in BOLTS: M -= cyl('x', -100, -40, BOLT_Y, z, 5.5) + cyl('x', -100, SEAT, BOLT_Y, z, 10.2)
    return M


def body():
    M = layers([(FRONT, outline(2, 2, 10)), (FRONT - 10, outline()), (SPLIT, outline())]) + layers([(FRONT, outline(2, 2, 10)), (FRONT - 2, outline(0, 0, 8))])
    I = layers([(FRONT - WALL, outline(WALL, WALL, 10 + 1.3)), (FRONT - 10 - 1.3, outline(WALL, WALL, WALL)), (SPLIT - 1, outline(WALL, WALL, WALL))])
    M -= I
    K = []                                                                # inside, trimmed to the shell
    K.append(box(FRONT - 1, SPLIT + .5, -IN_Y - 1.5, IN_Y + 1.5, *SHELF))
    for h in HOOKS:                                                       # closed pockets for the hooks
        w = (h - DROP - .8, h + ARM); p = (HY[0] - .7, HY[1] + .7); d = RBACK - HWALL - .45 - 6.2 - 1.2
        for f in (lambda q: q, mir):
            K.append(f(box(d - 1.8, FRONT - .5, p[0] - 1.3, HW - 1, w[0] - 6, h + ARM + LIP + 3)))
    for x, z in CSCREWS: K.append(both(cyl('y', HW - WALL - 6.5, HW - 1, x, z, 8.5)))
    for y, z in COVER_SCREWS: K.append(both(cyl('x', SPLIT, SPLIT + 10, y, z, 8.5) + box(SPLIT, SPLIT + 10, y, HW - 1, z - 4.25, z + 4.25)
                                            + layers([(SPLIT + 10, cs([(y - 4, z - 4), (HW - 1, z - 4), (HW - 1, z + 4), (y - 4, z + 4)])), (SPLIT + 20, cs([(HW - 2, z - 4), (HW - 1, z - 4), (HW - 1, z + 4), (HW - 2, z + 4)]))])))
    hull = layers([(FRONT - .5, outline(2.5, 2.5, 9.5)), (FRONT - 10, outline(.5, .5, .5)), (SPLIT, outline(.5, .5, .5))])
    M += add(K) ^ hull
    C = []
    for h in HOOKS:
        w = (h - DROP - .8, h + ARM); p = (HY[0] - .7, HY[1] + .7); d = RBACK - HWALL - .45 - 6.2 - 1.2
        for f in (lambda q: q, mir):
            C += [f(box(d, FRONT + 1, *p, *w)), f(box(d, FRONT - HWALL, *p, w[0], h + ARM + LIP + 1.2))]
    for x, z in CSCREWS: C.append(both(cyl('y', HW - WALL - 5, HW + 1, x, z, INSERT)))
    for y, z in COVER_SCREWS: C.append(both(cyl('x', SPLIT - 1, SPLIT + 7, y, z, INSERT)))
    for y0, y1 in ((-46, -14), (14, 46)): C.append(slot(-138, -96, y0, y1, SHELF[0] - 1, SHELF[1] + 1, 6))       # battery leads
    C.append(slot(-136, -98, -8, 8, SHELF[0] - 1, SHELF[1] + 1, 6))                                             # balance leads, BMS cables
    C.append(slot(-122, -96, -38, -22, Z0 - 1, Z0 + WALL + 1, 6))                                                 # output lead, XT90 passes
    for x in (-128, -90.5): C.append(slot(x - 1.2, x + 1.2, -33, -27, Z0 - 1, Z0 + 20, 1.1))                    # zip tie for the output lead
    C.append(cyl('y', -HW - 1, -HW + WALL + 1, SWITCH[0], SWITCH[1], SWITCH[2]))
    for z in (160.0, 262.0):                                              # strap round both batteries
        for y in (-49.0, 49.0): C.append(box(FRONT - 8, FRONT + 1, y - 2, y + 2, z - 13, z + 13))
        C.append(box(FRONT - 1.4, FRONT + 1, -51, 51, z - 13, z + 13))
    for y in HANDLE_YS: C += [both(cyl('z', Z1 - 10, Z1 + 1, HANDLE_X, y, 3.4)), both(cyl('z', Z1 - WALL, Z1 - WALL + 1.7, HANDLE_X, y, 6.6, 3.4))]
    return M - add(C)


def led_frame(y_out, x_out):
    """maps local (u across the bar, v along z, w inward) onto the left 45 deg edge of the cover"""
    s = np.sqrt(.5); return np.array([[s, 0, s, x_out], [s, 0, -s, y_out], [0, 1, 0, LED_Z]], float)


def cover():
    L = [(SPLIT, outline()), (REAR + 20, outline()), (REAR + 10, outline(0, 10, 10)), (REAR, outline(10, 20, 20))]
    M = Manifold.batch_hull([ex_x(C, x - (.01 if x == SPLIT else 0), x + (0 if x == SPLIT else .01)) for x, C in L])
    q = WALL * (np.sqrt(2) - 1)
    I = Manifold.batch_hull([ex_x(C, x, x + .01) for x, C in [(SPLIT + 1, outline(3, 3, 3)), (REAR + 20 + q, outline(3, 3, 3)), (REAR + 10 + q, outline(3, 10 + 3, 10 + 3)),
                             (REAR + WALL, outline(10 - WALL + 3 + q, 20 - WALL + 3 + q, 20 - WALL + 3 + q))]])
    M -= I; hull = Manifold.batch_hull([ex_x(C, x, x + .01) for x, C in [(SPLIT - .01, outline(.5, .5, .5)), (REAR + 20, outline(.5, .5, .5)), (REAR + 10, outline(.5, 10.5, 10.5)), (REAR + .5, outline(10.5, 20.5, 20.5))]])
    K, C = [], []
    K.append(box(SPLIT - 6, SPLIT, -45, 45, Z1 - WALL - 2.2, Z1 - .6))                                   # base of the top tongue
    for y, z in COVER_SCREWS:
        K.append(both(cyl('x', REAR, SPLIT, y, z, 9.6)))
        C.append(both(cyl('x', REAR - 1, SPLIT + 1, y, z, 3.4) + cyl('x', REAR - 1, SPLIT - 4, y, z, 6.6)))
    for y, z in BMS_CLIPS:
        K.append(both(cyl('x', REAR, REAR + WALL + RIB + 17.2, y, z, 8.0)))
        C.append(both(cyl('x', REAR + WALL + RIB + 10, SPLIT + 1, y, z, INSERT)))
    for z in np.arange(112, 252, 9.0): K.append(box(REAR + 1, REAR + WALL + RIB, -46, 46, z - 1, z + 1))   # the BMS stands off the wall on ribs
    # LED bars
    T = led_frame(HW - 5, REAR + 5); a, b, _ = STICK
    fr = Manifold.cube((b + 3.4, a + 3.6, 4.6)).translate((-b / 2 - 1.7, -a / 2 - 1.8, WALL - .6)) - Manifold.cube((b + .6, a + .8, 9)).translate((-b / 2 - .3, -a / 2 - .4, WALL))
    fr -= Manifold.cube((30, 9, 9)).translate((-15, -a / 2 - 3, WALL + 1.6)) + Manifold.cube((30, 9, 9)).translate((-15, a / 2 - 6, WALL + 1.6))    # wires
    K.append(both(fr.transform(T)))
    for i in range(8): C.append(both(Manifold.cube((8.4, LED_PITCH - 1.8, 9)).translate((-4.2, (i - 3.5) * LED_PITCH - (LED_PITCH - 1.8) / 2, -4)).transform(T)))
    # vents, in the face that prints on the bed
    for z in list(np.arange(116.5, 142, 9.0)) + list(np.arange(224.5, 250, 9.0)): C.append(ex_x(cs([(-40, z - 1.8), (40, z - 1.8), (43, z + 1.8), (-43, z + 1.8)]), REAR - 1, REAR + 6))
    # shallow panel in the back face
    p = cs([(-46, 150), (46, 150), (46, 208), (38, 216), (-38, 216), (-46, 208)]); C.append(ex_x(p - p.offset(-2, JoinType.Miter), REAR - 1, REAR + 1.0))
    M += add(K) ^ hull
    M += box(SPLIT - 6, SPLIT + 7, -45, 45, Z1 - WALL - 2.2, Z1 - WALL - .2)                              # tongue under the body's top wall
    M = M - add(C)
    return M


def clip():
    """left clip: a flat profile, printed on its front edge"""
    y0, y1 = HW, HW + 4
    F = ex_x(cs([(y0, FOOT[0]), (y1 - 1, FOOT[0]), (y1, FOOT[0] + 1), (y1, FOOT[1] - 2), (y1 - 1.2, FOOT[1]), (y0, FOOT[1])]), *FX)
    f0, f1 = HW + .2, HW + 3.0
    F += ex_x(cs([(y0, FOOT[1] - 8), (y1, FOOT[1] - 8), (y1, FOOT[1] - 2), (f1, FOOT[1] + 3), (f1, CZ + 2), (f1 + 7, CZ + 14), (f1 + 7, CZ + 17), (f1 + 4.6, CZ + 17), (f0, CZ + 4),
                  (f0, CZ), (RELIEF_Y + .4, CZ), (RELIEF_Y + .4, CZ - 1.8), (RELIEF_Y + 3.4, CZ - 5), (f0, CZ - 6.5), (f0, FOOT[1])]), *FINX)
    F -= ex_x(cs([(f0 - 9, FOOT[1]), (f0, FOOT[1]), (f0, FOOT[1] - 1.5), (f0 - 9, FOOT[1] - 1.5)]), -200, 0) ^ box(-200, 0, 0, HW, 0, 400)
    # lead-in so the barb rides over the rail if the pack isn't lifted quite far enough
    F -= Manifold.batch_hull([box(FINX[1] - 4, FINX[1] + 1, RELIEF_Y - 1, RELIEF_Y + .4, CZ - 7, CZ + 1), box(FINX[1], FINX[1] + 1, RELIEF_Y - 1, RELIEF_Y + 4, CZ - 7, CZ + 1)])
    for x, z in CSCREWS: F -= cyl('y', HW - 1, HW + 9, x, z, 3.4) + cyl('y', HW + 2.2, HW + 9, x, z, 3.4, 3.4 + 2 * 6.8 * 1.0)
    return F


def handle():
    o = cs([(-56, 0), (56, 0), (56, 9), (43, HANDLE_H), (-43, HANDLE_H), (-56, 9)]); i = cs([(-36, 5), (36, 5), (36, 9), (31, 15.5), (-31, 15.5), (-36, 9)])
    i = i + cs([(-32, -1), (32, -1), (32, 6), (-32, 6)])
    M = ex_x(o - i, HANDLE_X - 9, HANDLE_X + 9)
    for y in HANDLE_YS: M -= both(cyl('z', -1, 6.5, HANDLE_X, y, INSERT))
    return M.translate((0, 0, Z1))


def bms_clip():
    """holds the edge of the BMS; slotted, so it takes boards 100 to 110 mm wide"""
    M = box(0, 18, -6, 6, 0, 3)
    M -= Manifold.batch_hull([cyl('z', -1, 4, 5, 0, 3.4), cyl('z', -1, 4, 9, 0, 3.4)]); return M
def diffuser(): return box(0, STICK[0] - .3, 0, STICK[1] - .3, 0, .8)


def panel(m):
    y, z, d = CABLE; M = man(m)
    M -= cyl('x', -80, -40, y, z, d)
    for s in (-1, 1): M -= box(-80, -40, y + s * 5.5 - 1, y + s * 5.5 + 1, z + 12, z + 17)                    # zip tie for the cable
    return M


def build(src, out):
    os.makedirs(os.path.join(out, 'print'), exist_ok=True)
    bp = trimesh.load(os.path.join(src, 'back_panel.stl')); r = rail(back_surface(bp)); c = clip()
    P = {'pack_rail_L': r, 'pack_rail_R': mir(r), 'pack_body': body(), 'pack_cover': cover(), 'pack_clip_L': c, 'pack_clip_R': mir(c), 'pack_handle': handle()}
    if len(bp.ray.intersects_location([[-300, CABLE[0], CABLE[1]]], [[1, 0, 0]])[0]): P['back_panel'] = panel(bp)
    down = {'pack_rail_L': (0, 1, 0), 'pack_rail_R': (0, -1, 0), 'pack_body': (1, 0, 0), 'pack_cover': (-1, 0, 0), 'pack_clip_L': (1, 0, 0), 'pack_clip_R': (1, 0, 0), 'pack_handle': (1, 0, 0)}
    for n, M in P.items():
        M = max(M.decompose(), key=lambda q: q.volume()) if sum(q.volume() for q in M.decompose()) - max(q.volume() for q in M.decompose()) < 1 else M
        P[n] = M; t = tri(M); t.export(os.path.join(out, n + '.stl'))
        if n == 'back_panel':
            a, b = (trimesh.load(os.path.join(src, q, n + '.stl'), process=False).triangles.reshape(-1, 3) for q in ('', 'print'))
            U, S, V = np.linalg.svd((a - a.mean(0)).T @ (b - b.mean(0))); Q = np.eye(4); Q[:3, :3] = V.T @ U.T
        else: Q = trimesh.geometry.align_vectors(down[n], (0, 0, -1))
        p = t.copy(); p.apply_transform(Q); report(n, t, p, out)
    t = tri(P['pack_body'] ^ box(-122.5, -80, 50, 75, 118, 219)); p = t.copy(); p.apply_transform(trimesh.geometry.align_vectors((1, 0, 0), (0, 0, -1)))
    report('fit_test_pack_corner_L', t, p, out)                          # one hook window and the clip's screw holes
    for n, M in (('pack_bms_clip_x4', bms_clip()), ('pack_led_diffuser_x2', diffuser())): t = tri(M); report(n, t, t.copy(), out); P[n] = M
    return P
def report(n, t, p, out):
    if n == 'pack_body': p.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2 if np.ptp(p.bounds, axis=0)[0] > np.ptp(p.bounds, axis=0)[1] else 0, (0, 0, 1)))
    p.apply_translation(-np.array([*p.bounds.mean(0)[:2], p.bounds[0, 2]])); p.export(os.path.join(out, 'print', n + '.stl'))
    print(f'{n:22s} {"ok   " if t.is_watertight and t.body_count == 1 else "CHECK"} bodies {t.body_count}  {t.volume / 1000:6.1f} cm3  {np.ptp(p.bounds, axis=0).round(1)}')

if __name__ == '__main__':
    if len(sys.argv) != 3: sys.exit(__doc__)
    build(sys.argv[1], sys.argv[2])
