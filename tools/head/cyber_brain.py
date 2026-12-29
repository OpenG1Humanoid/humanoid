"""Cyber brain head for OpenG1: the brain scan in STL/head/cameras/cyber_brain/source/T1sess1.stl, standing
on its brain stem inside a sensor ring, under a clear dome.

  cyber_brain/no_camera/frame_mm.stl   neck + sensor ring + brain, one print
  cyber_brain/pi_stereo/frame_mm.stl   ... with two Raspberry Pi Camera Modules in the front of the ring
  cyber_brain/realsense/frame_mm.stl   ... with a RealSense D455 in the front of the ring
  cyber_brain/dome_mm.stl              the dome, printed separately in clear PETG, screwed to the ring

Layout (head frame: +x forward, +y left, +z up, mm; the neck axis is at x = -5, y = 0):
  * the neck foot and column below z = 370 are the stock ones (bore, the four neck screw holes); a taper
    joins them to the ring floor,
  * the ring is a band round the neck axis, 176 mm across and 40 mm high, on a 4 mm floor. Inside it,
    4 bosses at the top take M3 heat-sets for the dome, and 6 bosses round the band take M3 heat-sets
    from outside for extra sensors (IMU, distance sensors, microphones, lights),
  * the brain is the scan scaled by BRAIN_SCALE and hollowed (3 mm walls, 45 degree roof inside). It
    stands on a post under its brain stem, and on two short posts under the temporal lobes,
  * cameras sit in a pod on the front of the ring, their cables go back into the ring and down the
    Ø18 neck bore, which opens in the ring floor in front of the brain stem post.

Run from the repo root:
    python tools/head/cyber_brain.py STL/head STL/head/cameras/cyber_brain/source/T1sess1.stl STL/head/cameras/cyber_brain
Needs numpy, scipy, trimesh, manifold3d, scikit-image (and tools/head/skull_head.py for the hollowing).
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, OpType

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import skull_head as SK                                     # hollow(), neck parts, mesh helpers
from skull_head import to_man, to_tri, box, cyl_z, cyl_x, cyl_y, rrect_x

AX, AY = -5.0, 0.0                                          # neck axis
# ---------------------------------------------------------------- ring
RING = dict(r_out=88.0, wall=4.0, z0=400.0, floor=4.0, h=40.0)
DOME_BOSSES = [45.0, 135.0, 225.0, 315.0]                   # degrees from +x, M3 heat-sets in the ring top
SENSOR_BOSSES = [60.0, 90.0, 120.0, 240.0, 270.0, 300.0]    # M3 heat-sets in the band, from outside
SENSOR_Z = 420.0
HEATSET = dict(d=4.0, boss_d=9.0, depth=6.0)
# ---------------------------------------------------------------- brain
BRAIN_SCALE = 1.3
BRAINSTEM_RAW = np.array([-14.1, -0.4, 0.0])               # bottom of the brain stem, scan frame after turning
STEM_AT = np.array([-28.0, 0.0])                            # post under the brain stem, clear of the neck bore
BRAIN_LIFT = 10.0                                           # brain stem bottom above the ring floor
STEM_R, PIN_R = 7.0, 4.0
# ---------------------------------------------------------------- dome
DOME = dict(rz=102.0, wall=2.0, flange_in=70.0, flange_t=3.0, hole_d=3.4)
# ---------------------------------------------------------------- cameras, in the pod on the front of the ring
CAM_Z = 420.0
D455 = dict(w=124.0, d=26.0, h=29.0, fit=0.25, r=5.0, wall=2.5, x_front=95.0, tripod_d=6.6)
PI = dict(y=40.0, x_front=86.0, w=25.0, h=23.86, lens_from_top=9.46, holes_dy=10.5, holes_dz=(7.46, -5.04),
          pcb_t=1.0, lens_h=10.5, fit=0.25, post_d=5.0, pilot_d=1.6, pilot_l=5.0, wall=2.5)


def floor_top():
    return RING['z0'] + RING['floor']


def ring_top():
    return RING['z0'] + RING['h']


def polar(deg, r):
    a = np.radians(deg)
    return AX + r * np.cos(a), AY + r * np.sin(a)


# ================================================================= the brain
def place_brain(path):
    m = trimesh.load(path)
    m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(-90), [0, 0, 1]))   # front +y -> +x
    T = np.eye(4) * BRAIN_SCALE; T[3, 3] = 1
    target = np.array([STEM_AT[0], STEM_AT[1], floor_top() + BRAIN_LIFT])
    T[:3, 3] = target - BRAIN_SCALE * BRAINSTEM_RAW
    m.apply_transform(T)
    return m


def brain_posts(m):
    """the brain stem post, and a short post under the lowest point of each temporal lobe"""
    P = [cyl_z(floor_top() - 1, floor_top() + BRAIN_LIFT + 6, *STEM_AT, STEM_R)]
    v = m.vertices
    for s in (1, -1):
        sel = v[(v[:, 0] > AX + 5) & (s * v[:, 1] > 15)]
        lo = sel[sel[:, 2].argmin()]
        P.append(cyl_z(floor_top() - 1, lo[2] + 4, lo[0], lo[1], PIN_R, n=32))
    return Manifold.batch_boolean(P, OpType.Add)


# ================================================================= ring and neck
def ring_body():
    R, z0 = RING['r_out'], RING['z0']
    band = cyl_z(z0, ring_top(), AX, AY, R, n=180) - cyl_z(floor_top(), ring_top() + 1, AX, AY, R - RING['wall'], n=180)
    parts = [band]
    for deg in DOME_BOSSES:                                  # dome screw bosses, inside the band at the top
        x, y = polar(deg, R - RING['wall'] / 2 - 2)
        parts.append(cyl_z(ring_top() - 15, ring_top(), x, y, HEATSET['boss_d'] / 2, n=32))
    for deg in SENSOR_BOSSES:                                # sensor bosses, radial, inside the band
        a = np.radians(deg)
        b = Manifold.cylinder(HEATSET['depth'] + 4, HEATSET['boss_d'] / 2, HEATSET['boss_d'] / 2, 32)
        b = b.rotate((0, 90, 0)).translate((R - HEATSET['depth'] - 4, 0, 0)).rotate((0, 0, deg)).translate((AX, AY, SENSOR_Z))
        parts.append(b)
    M = Manifold.batch_boolean(parts, OpType.Add)
    for deg in DOME_BOSSES:
        x, y = polar(deg, R - RING['wall'] / 2 - 2)
        M = M - cyl_z(ring_top() - HEATSET['depth'], ring_top() + 1, x, y, HEATSET['d'] / 2, n=24)
    for deg in SENSOR_BOSSES:
        h = Manifold.cylinder(HEATSET['depth'] + 1, HEATSET['d'] / 2, HEATSET['d'] / 2, 24)
        h = h.rotate((0, 90, 0)).translate((R - HEATSET['depth'], 0, 0)).rotate((0, 0, deg)).translate((AX, AY, SENSOR_Z))
        M = M - h
    return M


def neck(head_dir):
    frame = to_man(trimesh.load(os.path.join(head_dir, 'frame_mm.stl')))
    N = frame ^ (box(-200, 200, -200, 200, 300, 346) + cyl_z(300, 370, AX, AY, 44))
    return N + cyl_z(368, RING['z0'] + 0.5, AX, AY, 31, 26)


def base(head_dir, brain_path):
    bm = place_brain(brain_path)
    brain = SK.hollow(to_man(bm))
    M = Manifold.batch_boolean([neck(head_dir), ring_body(), brain, brain_posts(bm)], OpType.Add)
    M = M - cyl_z(320, floor_top() + 0.5, AX, AY, SK.BORE_R)          # neck bore opens in the ring floor
    return M, bm


# ================================================================= cameras
def with_d455(M):
    D = D455
    hy, hz = D['w'] / 2 + D['fit'], D['h'] / 2 + D['fit']
    xf, z, w = D['x_front'], CAM_Z, D['wall']
    xb = xf - D['d'] - D['fit']
    pod = rrect_x(xb - w, xf, -hy - w, hy + w, RING['z0'], z + hz + w, D['r'] + w)
    M = M + pod
    M = M - rrect_x(xb, xf + 20, -hy, hy, z - hz, z + hz, D['r'])               # the camera, in from the front
    for s in (1, -1):                                                         # USB-C, either end, into the ring
        ya, yb = sorted((s * (hy - 22), s * (hy - 2)))
        M = M - box(xb - w - 10, xb + 0.1, ya, yb, z - 8, z + 8)
    tx = xb + D['d'] / 2                                                      # 1/4-20 tripod screw from underneath
    M = M - cyl_z(RING['z0'] - 1, z - hz + 0.1, tx, 0, D['tripod_d'] / 2, n=32)
    return M


def with_pi(M):
    P = PI
    adds, cuts = [], []
    for s in (1, -1):
        y, z = s * P['y'], CAM_Z
        xf = P['x_front'] - 0.5 - P['lens_h']            # PCB front: lens ends 0.5 mm inside the eye
        xb = xf - P['pcb_t']
        xp = xb - P['pilot_l']
        top = z + P['lens_from_top']
        ey = (y - P['w'] / 2 - P['fit'], y + P['w'] / 2 + P['fit'])
        ez = (top - P['h'] - P['fit'], top + P['fit'])
        w = P['wall']
        adds.append(rrect_x(xp - 8, P['x_front'], ey[0] - w, ey[1] + w, RING['z0'], ez[1] + w, 3))
        for dy in (-P['holes_dy'], P['holes_dy']):
            for dz in P['holes_dz']:
                adds.append(cyl_x(xp, xb, y + dy, z + dz, P['post_d'] / 2))
        cuts.append(box(xb - 0.01, P['x_front'] + 20, *ey, *ez))                     # board in from the front
        cuts.append(box(xp - 1, xb + 0.01, y - 11, y + 11, ez[0], ez[0] + 6.5))        # connector
        cuts.append(box(xp - 30, xb + 0.6, y - 9.5, y + 9.5, ez[0] - 0.5, ez[0] + 4.0))  # ribbon back into the ring
        for dy in (-P['holes_dy'], P['holes_dy']):
            for dz in P['holes_dz']:
                cuts.append(cyl_x(xp - 1, xb + 0.1, y + dy, z + dz, P['pilot_d'] / 2, n=16))
    M = M + Manifold.batch_boolean(adds, OpType.Add)
    return M - Manifold.batch_boolean(cuts, OpType.Add)


# ================================================================= dome
def dome():
    R, t = RING['r_out'], DOME['wall']
    z0 = ring_top()
    sphere = lambda rx, rz: Manifold.sphere(1.0, 160).scale((rx, rx, rz)).translate((AX, AY, z0))
    shell = (sphere(R - 4, DOME['rz']) - sphere(R - 4 - t, DOME['rz'] - t)) ^ box(-300, 300, -300, 300, z0, 700)
    flange = cyl_z(z0, z0 + DOME['flange_t'], AX, AY, R, n=180) - cyl_z(z0 - 1, z0 + DOME['flange_t'] + 1, AX, AY, DOME['flange_in'], n=180)
    D = shell + flange
    for deg in DOME_BOSSES:
        x, y = polar(deg, R - RING['wall'] / 2 - 2)
        D = D - cyl_z(z0 - 1, z0 + 10, x, y, DOME['hole_d'] / 2, n=24)
    return D


# ================================================================= main
def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    head_dir, brain_path = sys.argv[1], sys.argv[2]
    out = sys.argv[3] if len(sys.argv) > 3 else os.path.join(head_dir, 'cameras', 'cyber_brain')
    M, bm = base(head_dir, brain_path)
    versions = dict(no_camera=M, pi_stereo=with_pi(M), realsense=with_d455(M))
    D = dome()
    for name, V in versions.items():
        V = SK.largest(V)
        t = to_tri(V)
        os.makedirs(os.path.join(out, name), exist_ok=True)
        t.export(os.path.join(out, name, 'frame_mm.stl'))
        gap = (V ^ D).volume()
        print(f'{name:10s} pieces={len(V.decompose())} vol={V.volume() / 1000:.0f} cm3 size={np.round(t.extents, 1).tolist()} '
              f'z={t.bounds[:, 2].round(1).tolist()} overlap with dome={gap:.1f} mm3')
    td = to_tri(D)
    td.export(os.path.join(out, 'dome_mm.stl'))
    print(f'dome       pieces={len(D.decompose())} size={np.round(td.extents, 1).tolist()} vol={D.volume() / 1000:.0f} cm3')


if __name__ == '__main__':
    main()
