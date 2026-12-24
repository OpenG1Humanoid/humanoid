"""Shoulder roll: M3 nut traps in the shoulder pitch link for the 2 far-end servo ear screws.

At the far end of the shoulder roll servo the ear screws go up through the ear and the holder's thin tab
into the shoulder pitch link, where they used to tap into a 2.5 mm pilot. Now each has an M3 nut:

  - a hex pocket for an M3 nut (NUT_AF across flats, NUT_H deep) in the link, right on top of the holder's
    tab, so the nut bears straight on the tab and clamps the ear to it;
  - the screw is only 2.5 mm from the face of the link's holder pocket, so the hex runs out into that face
    as a slot the nut slides in through, sideways, before the holder goes in. The holder's wall then sits
    0.25 mm in front of the slot and stops the nut falling out;
  - above the nut, the hole is opened to Ø CLEAR_D (to the old pilot depth) so the screw tip passes freely;
  - the holder's wall is only 2.74 mm from the screw, so its face gets a 0.2 mm hex relief where the nut's
    flat sits (the holder changes only there).

Use M3x8 (or M3x10) socket heads. Nothing else changes. Run once only, on the link from roll_ear_depth.py.

Run from tools/arm_fixes:  python roll_ear_nuts.py <arms_dir> [out_dir]      (writes both pitch links and holders)
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, CrossSection
from yaw_6803 import to_man, to_tri
from elbow_cable import world

NUT_AF, NUT_H = 5.7, 2.75       # M3 nut: 5.5 across flats, 2.4 thick
CLEAR_D, CLEAR_TOP = 3.3, 46.0  # screw clearance above the nut, up to the old pilot bottom
STEP_PROBE = 35.3


def build(src, out):
    for side in ('left', 'right'):
        W = world(src, side)
        rel = f'{side}/links/{side}_shoulder_pitch_link.stl'
        T = np.linalg.inv(W[f'{side}_shoulder_roll_cartridge']) @ W[f'{side}_shoulder_pitch_link']   # link -> holder
        L = to_man(trimesh.load(os.path.join(src, rel))).transform(T[:3, :])
        C = to_man(trimesh.load(os.path.join(src, f'{side}/actuators/shoulder_roll/{side}_shoulder_roll_cartridge.stl')))
        far = [p.mean(0) for p in C.slice(STEP_PROBE).to_polygons()
               if np.ptp(p[:, 0]) < 5 and len(p) > 10 and p.mean(0)[0] > 0]
        assert len(far) == 2, far
        tab_top = None
        for x, y in far:
            probe = Manifold.cylinder(6, 2.4, 2.4, 32).translate((x, y, STEP_PROBE)) - Manifold.cylinder(6, 1.8, 1.8, 32).translate((x, y, STEP_PROBE))
            tab_top = max(c.bounding_box()[5] for c in (C ^ probe).decompose())
            link_face = min(c.bounding_box()[2] for c in (L ^ probe.translate((0, 0, 0.5))).decompose())
            z0, z1 = tab_top + 0.1, tab_top + 0.1 + NUT_H
            r_c = NUT_AF / np.sqrt(3)
            hexa = CrossSection.circle(r_c, 6).rotate(30).translate((x, y))            # a flat faces the holder (-x)
            slot = CrossSection.square((3.0, 2 * r_c)).translate((x - 3.0, y - r_c))   # out to the pocket face (-x), corner to corner wide
            pocket = (hexa + slot).extrude(z1 - z0 + 0.3).translate((0, 0, z0 - 0.3))
            L = L - pocket - Manifold.cylinder(CLEAR_TOP - z1 + 0.1, CLEAR_D / 2, CLEAR_D / 2, 48).translate((x, y, z1 - 0.05))
            # the holder's wall is 2.74 mm from the screw, so its face is relieved 0.2 mm where the nut's flat sits
            relief = CrossSection.circle((NUT_AF + 0.2) / np.sqrt(3), 6).rotate(30).translate((x, y)).extrude(z1 - z0 + 0.1).translate((0, 0, z0 - 0.05))
            C = C - relief
            print(f'  {side} ({x:.1f},{y:.1f}): tab top {tab_top:.2f}, link face {link_face:.2f}, nut pocket z {z0:.2f}..{z1:.2f}, slot out to x {x - 3.0:.1f}')
        relc = f'{side}/actuators/shoulder_roll/{side}_shoulder_roll_cartridge.stl'
        for r, M in ((rel, L.transform(np.linalg.inv(T)[:3, :])), (relc, C)):
            t = to_tri(M); t = trimesh.Trimesh(t.vertices, t.faces, process=True)
            os.makedirs(os.path.dirname(os.path.join(out, r)), exist_ok=True)
            t.export(os.path.join(out, r))
            print(f'{r}: {"ok" if t.is_watertight and t.body_count == 1 else "CHECK"}  {t.volume / 1000:.2f} cm3')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    build(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else
          os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_roll_ear_nuts'))
