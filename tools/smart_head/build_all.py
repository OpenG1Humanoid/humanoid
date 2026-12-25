"""Build the smart head: STL/head/smart_head/.

    python tools/smart_head/build_all.py            # writes STL/head/smart_head/*.stl and runs the checks

Panels and the two flaps and servo gears are in the head frame (assembled, flaps shut), like STL/head/panel_*.
Straps and the speaker ring are flat, ready to print.
"""
import os, sys, json, numpy as np, trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
import popup, panels
from check_popup import run as check_run

OUT = os.path.join(HEAD, 'smart_head')
MIR = np.diag([1.0, -1.0, 1.0, 1.0])


def mirrored(m):
    m = m.copy(); m.apply_transform(MIR); return m


def write(M, name, report):
    t, ok = save(M, os.path.join(OUT, name))
    report[name] = dict(ok=bool(ok), volume_cm3=round(t.volume / 1000, 2), bodies=int(t.body_count))
    print(f'{name:32s} {"ok" if ok else "CHECK"}  {t.volume / 1000:6.2f} cm3')
    return t


def flat(M):
    t = to_tri(M); t.apply_translation(-t.bounds[0]); return to_man(t)


def main():
    report = {}
    frame = trimesh.load(os.path.join(HEAD, 'frame_mm.stl'))
    brows = trimesh.util.concatenate([trimesh.load(os.path.join(HEAD, f'brow_{s}_mm.stl')) for s in ('left', 'right')])
    obstacles = trimesh.util.concatenate([frame, brows])
    # front panels: panel_0 as designed, panel_4 = the same build on the mirrored panel_4, mirrored back
    for idx, side, mir in ((0, 'left', False), (4, 'right', True)):
        P = trimesh.load(os.path.join(HEAD, f'panel_{idx}_mm.stl'))
        Pw = mirrored(P) if mir else P
        pp = popup.Popup(Pw)
        print(f'--- panel_{idx} ({side}) pop-up checks')
        check_run(pp, mirrored(obstacles) if mir else obstacles, steps=6)
        parts = {f'panel_{idx}_mm.stl': pp.panel(), f'popup_flap_{side}.stl': pp.pod(), f'popup_servo_gear_{side}.stl': pp.servo_gear()}
        for name, M in parts.items():
            if mir:
                M = M.mirror((0, 1, 0))
            write(M, name, report)
    for idx in (1, 2, 3):
        M, straps, info, _ = panels.build(idx)
        print(f'--- panel_{idx}', json.dumps(info, default=float))
        write(M, f'panel_{idx}_mm.stl', report)
        for name, s in straps:
            write(flat(s), f'{name}.stl', report)


if __name__ == '__main__':
    main()
