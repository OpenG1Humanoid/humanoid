"""Shoulder yaw: the horn cup becomes a horn hub with a back, so the horn is held from both sides.

The 6803 rebuild (yaw_6803.py) put the micro horn in a 2.2 mm ring (`horn_cup`) with the horn's outline
cut right through it: nothing held the horn from the servo side, so under load it twisted out.
The holder, the bearing and part A's journal stay exactly as they are. Now:

  horn hub (part B, `horn_hub`)  same diameter as the cup (Ø20.4, so it still goes through the holder's
        ledge hole and carries the 6803's inner ring), but HUB_T thick: the horn's arms sit in GROOVE deep
        grooves on its top (same horn outline as before, arms to ARM_CLIP), on a FLOOR mm solid back. The
        middle of the back is open (APERTURE_D) for the horn's geared boss to go down onto the spline.
        2 M2 pilots (the same 2 x M2x12 through the key as before) and 2 peg sockets sit between the arms.
  part A (`hornplate`)  unchanged except for 2 pegs on the end of the journal, between the horn arms, that
        drop into the hub's sockets, so the twist goes horn -> hub -> pegs -> key and not only through the
        two small screws. (Two more screws won't fit: the key's M3 inserts are in the way.)

So the horn's arms are clamped between the end of the journal (the top) and the hub's back.

Run from tools/arm_fixes:  python yaw_horn_hub.py <arms_dir> <original_arms_dir> [out_dir]
  arms_dir           current STL/arms (part A is taken from here)
  original_arms_dir  the arm STLs at git commit 7aa2f41 (for the original horn pocket outline)
Run it once only (it adds the pegs to the current part A). Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, CrossSection
from yaw_6803 import to_man, to_tri, cyl, join_pts, JOIN, CUP, PLATE_DZ, SEAT_DEPTH

J1 = PLATE_DZ + SEAT_DEPTH        # end of part A's journal = top of the hub (plate frame), 11.95
HUB_R = CUP['r']                  # 10.2: passes the holder's ledge hole (10.6), carries the inner ring
GROOVE, FLOOR = CUP['t'], 1.5     # horn arm grooves 2.2 deep; solid back 1.5 (bottom 3.5 mm above the case top)
HUB_T = GROOVE + FLOOR
ARM_CLIP = CUP['arm_clip']        # 9.0, as before (horn arms trimmed to 9 mm)
APERTURE_D = 9.2                  # open middle of the back: the horn's boss goes through to the spline
PEG = dict(r=7.4, angles=(120.0, 300.0), d=2.0, len=1.8, socket_d=2.3, socket_depth=2.1)   # 1.2 mm wall to the grooves
PILOT_DEPTH = HUB_T - 0.3


def peg_pts():
    return [(PEG['r'] * np.cos(np.radians(a)), PEG['r'] * np.sin(np.radians(a))) for a in PEG['angles']]


def hub(P):
    z0 = J1
    H = cyl(HUB_R, z0, z0 + HUB_T) - cyl(APERTURE_D / 2, z0 - 1, z0 + HUB_T + 1, seg=96)
    grooves = (CrossSection.circle(ARM_CLIP, 96) - P.slice(14.85)).rotate(CUP['turn'])
    H = H - grooves.extrude(GROOVE + 1.0).translate((0, 0, z0 - 1.0))
    for x, y in join_pts():
        H = H - cyl(JOIN['pilot_r'], z0 - 1.0, z0 + PILOT_DEPTH, x, y, 32)
    for x, y in peg_pts():
        H = H - cyl(PEG['socket_d'] / 2, z0 - 1.0, z0 + PEG['socket_depth'], x, y, 48)
    return H


def pegs():
    M = None
    for x, y in peg_pts():
        c = cyl(PEG['d'] / 2, J1 - 0.5, J1 + PEG['len'], x, y, 48)
        M = c if M is None else M + c
    return M


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    src, orig = sys.argv[1], sys.argv[2]
    out = sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_yaw_hub')
    for side in ('left', 'right'):
        d = f'{side}/actuators/shoulder_yaw'
        P = to_man(trimesh.load(os.path.join(orig, d, f'{side}_shoulder_yaw_hornplate.stl')))
        A = to_man(trimesh.load(os.path.join(src, d, f'{side}_shoulder_yaw_hornplate.stl'))) + pegs()
        B = hub(P)
        os.makedirs(os.path.join(out, d), exist_ok=True)
        for name, M, shift in (('hornplate', A, 0.0), ('horn_hub', B, -J1)):
            t = to_tri(M); t.apply_translation((0, 0, shift))
            t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            ok = t.is_watertight and t.body_count == 1
            t.export(os.path.join(out, d, f'{side}_shoulder_yaw_{name}.stl'))
            print(f'{d}/{side}_shoulder_yaw_{name}.stl: {"ok" if ok else "CHECK"}  {t.volume / 1000:.2f} cm3')
        print(f'   hub: plate z {J1:.2f}..{J1 + HUB_T:.2f} (holder z {J1 - PLATE_DZ:.2f}..{J1 + HUB_T - PLATE_DZ:.2f})')


if __name__ == '__main__':
    main()
