"""The three back panels of the smart head.

  panel_1 (back left)   0.96" SSD1306 OLED (volts and amps), 2 power LEDs, and a shelf inside for the LM2596
                        buck regulator and a small current-sensor board (INA219 or similar), on slotted rails.
  panel_3 (back right)  8 x 8 LED matrix (MAX7219 module with a 32 x 32 mm 1088AS matrix), 1 power LED.
  panel_2 (back)        28 mm speaker behind a grille, INMP441 I2S MEMS microphone, BH1750 (GY-302) light
                        sensor, 2 power LEDs.

Positions are in each panel's frame (common.panel_frame): t along the panel, z up, from the panel centroid.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, CrossSection
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from features import Local, board_mount, led_mount, grille, rbox

OLED = dict(pos=(-9.0, 5.0), part=(27.8, 28.3, 2.7), win=(24.0, 14.0), win_offset=(0.0, 2.2))
MATRIX = dict(pos=(0.0, -1.0), part=(32.3, 32.3, 9.6), win=(31.2, 31.2))
SPEAKER = dict(pos=(-16.0, -1.0), d=28.4, rim=1.2, grille_r=11.5, ring=(36.0, 21.0, 2.0))
MIC = dict(pos=(17.0, 8.5), part=(14.4, 14.4, 1.7), port_r=2.6)
LIGHT = dict(pos=(17.0, -10.0), part=(18.9, 14.3, 1.7), win=(8.0, 4.5), chip=(7.0, 5.0, 1.3))
LEDS = {1: [(16.0, 13.0), (16.0, 1.0)], 3: [(24.0, 12.0)], 2: [(1.0, 13.0), (1.0, -13.0)]}
SHELF = dict(t=(-27.0, 29.0), depth=48.0, z_top=-18.5, thick=3.0, rail_h=3.0, rail_w=11.0, slot_w=6.5,
             zones=[dict(t_c=-13.5, rows=7.2, name='LM2596'), dict(t_c=14.5, rows=8.5, name='current sensor')])


def strap_out(strap, name, out, straps):
    straps.append((name, strap))


def build_panel_1(P, F, E):
    add, cut, straps, info = [], [], [], {}
    lo = Local(P, F, *OLED['pos'])
    a, c, s, inf = board_mount(P, E, lo, OLED['part'], OLED['win'], seat_min=1.2, win_offset=OLED['win_offset'])
    add.append(a); cut.append(c); straps.append(('oled_strap', s)); info['oled'] = inf
    for k, p in enumerate(LEDS[1]):
        a, c = led_mount(E, Local(P, F, *p)); add.append(a); cut.append(c)
    shelf, scut, sinfo = regulator_shelf(P, F, E)
    add.append(shelf); cut.append(scut); info['shelf'] = sinfo
    return add, cut, straps, info


def regulator_shelf(P, F, E):
    """Shelf inside the panel's bottom edge, sticking into the head. Two zones of raised rails, each with a
    pair of 6.5 mm slots running into the head (the boards' long way), for M3 (or M2.5) screws with
    washers and nuts: the screws slide along the slots and 1.5 mm either way across them."""
    s = SHELF
    t0, t1 = s['t']
    zt, th = s['z_top'], s['thick']
    # inner surface of the panel along the shelf's front edge
    inner = min(outer_n(P, F, t, zt)[1] for t in np.linspace(t0, t1, 15))
    n_front = inner + 1.0                                  # into the panel by 1 mm (fused)
    n_back = n_front - s['depth']
    plate = box(t0, t1, n_back, n_front + 6.0, zt - th, zt)
    plate = F.M(plate) ^ E.translate(tuple(-F.n * 0.0))   # clipped by the outside of the panel
    rails = None
    cut = None
    for zn in s['zones']:
        for sg in (-1, 1):
            tc = zn['t_c'] + sg * zn['rows']
            r = box(tc - s['rail_w'] / 2, tc + s['rail_w'] / 2, n_back + 2.0, n_front - 4.0, zt, zt + s['rail_h'])
            rails = r if rails is None else rails + r
            sl = slot2d(s['depth'] - 12.0, s['slot_w']).extrude(th + s['rail_h'] + 2).rotate((0, 0, 90)).translate((tc, 0.5 * (n_back + n_front) - 1.0, zt - th - 1))
            cut = sl if cut is None else cut + sl
    # two gussets up the panel's inside at the ends
    gus = None
    for tg in (t0, t1 - 3.0):
        tri = CrossSection([np.array([[n_front + 6, zt], [n_back + 8.0, zt], [n_front + 6, zt + 24.0]])])
        g = tri.extrude(3.0)                                # in (n, z) plane, along +t
        g = g.transform(np.array([[0, 0, 1, tg], [1, 0, 0, 0], [0, 1, 0, 0]], float))
        gus = g if gus is None else gus + g
    shelf = plate + (F.M(rails)) + (F.M(gus) ^ E)
    info = dict(n_front=round(n_front, 2), z=(zt - th, zt), size=(t1 - t0, s['depth']))
    return shelf, F.M(cut), info


def build_panel_3(P, F, E):
    add, cut, straps, info = [], [], [], {}
    lo = Local(P, F, *MATRIX['pos'])
    # bosses above and below (the strap runs up the panel), clear of a 50 mm kit PCB to one side
    lo2 = lo
    lo2.T, lo2.V = lo.V, -lo.T
    a, c, s, inf = board_mount(P, E, lo2, (MATRIX['part'][1], MATRIX['part'][0], MATRIX['part'][2]),
                               (MATRIX['win'][1], MATRIX['win'][0]), seat_min=0.6, pad_margin=2.0, boss_gap=2.5, win_r=0.6)
    add.append(a); cut.append(c); straps.append(('matrix_strap', s)); info['matrix'] = inf
    for p in LEDS[3]:
        a, c = led_mount(E, Local(P, F, *p)); add.append(a); cut.append(c)
    return add, cut, straps, info


def build_panel_2(P, F, E):
    add, cut, straps, info = [], [], [], {}
    # speaker: round pocket for the rim, grille, ring retainer screwed to bosses above and below
    lo = Local(P, F, *SPEAKER['pos'])
    lo.T, lo.V = lo.V, -lo.T
    d = SPEAKER['d']
    sag = lo.sag(d, d)
    seat = sag + 3.0                       # deeper than the other parts so the ring's bosses get a usable pilot
    back = seat + SPEAKER['rim']
    bx = d / 2 + 3.0
    pad = Manifold.cylinder(back + 20, d / 2 + 3.5, d / 2 + 3.5, 96).translate((0, 0, -back))
    for sg in (-1, 1):
        pad = pad + Manifold.cylinder(back + 20, 3.0, 3.0, 40).translate((sg * bx, 0, -back))
    add.append(lo.M(pad) ^ E)
    c = Manifold.cylinder(30, d / 2, d / 2, 96).translate((0, 0, -back - 30 + 0.0)).translate((0, 0, 30 - seat))
    c = Manifold.cylinder(back + 30 - seat, d / 2, d / 2, 96).translate((0, 0, -back - 30))
    pl = min(5.5, min(back - lo.depth_at(sg * bx, 0) - 1.2 for sg in (-1, 1)))
    for sg in (-1, 1):
        c = c + Manifold.cylinder(pl + 0.5, 0.8, 0.8, 24).translate((sg * bx, 0, -back - 0.5))
    cut.append(lo.M(c) + grille(lo, SPEAKER['grille_r']))
    ro, ri, rt = SPEAKER['ring']
    ring = CrossSection.circle(ro / 2, 96) - CrossSection.circle(ri / 2, 96)
    ring = ring + rounded_rect(2 * bx + 6, 6, 1.5)
    ring = ring - CrossSection.circle(ri / 2, 96)
    ring = ring.extrude(rt)
    for sg in (-1, 1):
        ring = ring - Manifold.cylinder(10, 1.1, 1.1, 24).translate((sg * bx, 0, -1))
    straps.append(('speaker_ring', ring)); info['speaker'] = dict(sag=round(sag, 2), seat=round(seat, 2), boss=round(bx, 2), pilot=round(pl, 1))
    # microphone: pocket, sound port (7 small holes), strap
    lo = Local(P, F, *MIC['pos'])
    a, c, s, inf = board_mount(P, E, lo, MIC['part'], (0.1, 0.1), seat_min=1.6)
    port = None
    for k in range(7):
        x, y = (0.0, 0.0) if k == 0 else (1.5 * np.cos(np.radians(60 * k)), 1.5 * np.sin(np.radians(60 * k)))
        h = Manifold.cylinder(40, 0.55, 0.55, 16).translate((x, y, -20))
        port = h if port is None else port + h
    add.append(a); cut.append(c + lo.M(port)); straps.append(('mic_strap', s)); info['mic'] = inf
    # light sensor
    lo = Local(P, F, *LIGHT['pos'])
    cw, ch, cz = LIGHT['chip']
    a, c, s, inf = board_mount(P, E, lo, LIGHT['part'], LIGHT['win'], seat_min=1.0 + cz,
                               extra_pocket=(cw, ch, -cz, 0.01), win_r=2.0)
    add.append(a); cut.append(c); straps.append(('light_strap', s)); info['light'] = inf
    for p in LEDS[2]:
        a, c = led_mount(E, Local(P, F, *p)); add.append(a); cut.append(c)
    return add, cut, straps, info


BUILD = {1: build_panel_1, 2: build_panel_2, 3: build_panel_3}


def build(i, frame=None):
    P = trimesh.load(os.path.join(HEAD, f'panel_{i}_mm.stl'))
    F = panel_frame(P)
    E = envelope(P, F)
    add, cut, straps, info = BUILD[i](P, F, E)
    M = to_man(P)
    for a in add:
        M = M + a
    for c in cut:
        M = M - c
    M = max(M.decompose(), key=lambda b: b.volume())      # drop zero-volume slivers from the booleans
    return M, straps, info, (P, F)


if __name__ == '__main__':
    for i in (1, 2, 3):
        M, straps, info, _ = build(i)
        print(i, info, 'bodies', len(M.decompose()))
