"""Room for a longer micro servo body in the wrist pitch and wrist roll joints.

The micro servos used are a little taller (case top to bottom) than the MG90S the holders were drawn
for, so the bottom of the case stands out past where the holder ends.

  wrist pitch: the servo goes in from the back and its case top seats on the front ring, so the
      bottom of the case sticks out of the back of the holder onto the cap. The cap gets a recess the
      shape of the servo (+0.2 mm) down to the top of the 6803 bearing (2.0 mm into the cap). The cap
      lip and the bridge over the cable tunnel under the servo's far end are what it cuts; the bearing
      seat itself is untouched. The bottom of the case can now come out up to 2.4 mm further than
      an MG90S before it would reach the bearing / idler pin (0.5 mm clearance kept).

  wrist roll: the servo goes in bottom first and its top stood proud at the front. The holder's floor
      is cut out under the servo (servo shape + 0.1 mm), so the case can sink in until it rests on the
      forearm itself, 2.7 mm deeper than before. The lead hole at the shaft end is made 2.6 mm taller
      to match, so the lead still comes straight out.

Run from tools/arm_fixes:  python servo_recess.py <arms_dir> [out_dir]
Needs numpy, trimesh, manifold3d.
"""
import os, sys, numpy as np, trimesh
from manifold3d import Manifold, Mesh, CrossSection, JoinType

PITCH = dict(z_body=23.0, offset=0.2, cut_to=-2.0)            # cap recess, wrist pitch holder frame
ROLL = dict(z_body=16.0, offset=0.1, floor=(23.0, 26.25),     # holder floor cut-out, wrist roll holder frame
            hole_top=26.2)                                    # lead hole made taller, up to here


def to_man(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


def to_tri(M):
    g = M.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)


def world(src, side):
    os.environ['ARMS_SRC'] = src
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import asm
    md = asm.mods(side); parent = {v['child']: k for k, v in md.items() if v['child']}
    W = {}
    for k, v in md.items():
        C = md[k]['M']; kk = k
        while kk in parent:
            kk = parent[kk]; C = md[kk]['M'] @ C
        W[k] = C
        for p, Mp in v['parts'].items():
            W[p] = C @ Mp
    return W


def servo_outline(C, z, offset):
    """the servo body pocket of a holder at height z (the closed hole that isn't the outside)"""
    holes = (CrossSection.square((80, 80)).translate((-40, -40)) - C.slice(z)).decompose()
    inner = [h for h in holes if h.bounds()[0] > -39 and h.bounds()[2] < 39]
    return max(inner, key=lambda c: c.area()).offset(offset, JoinType.Miter)


def save(M, out, rel):
    t = to_tri(M)
    os.makedirs(os.path.dirname(os.path.join(out, rel)), exist_ok=True)
    t.export(os.path.join(out, rel))
    return t.is_watertight and t.body_count == 1


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out_servo_recess')
    import elbow_cable as EC
    for side in ('left', 'right'):
        sg = 1.0 if side == 'left' else -1.0
        W = world(src, side)
        # ---- wrist pitch: recess in the cap
        Cp = to_man(trimesh.load(os.path.join(src, f'{side}/actuators/wrist_pitch/{side}_wrist_pitch_cartridge.stl')))
        cs = servo_outline(Cp, PITCH['z_body'], PITCH['offset'])
        recess = cs.extrude(1.0 - PITCH['cut_to']).translate((0, 0, PITCH['cut_to']))
        rel = f'{side}/actuators/wrist_pitch/{side}_wrist_pitch_cap.stl'
        K = to_man(trimesh.load(os.path.join(src, rel)))
        T = np.linalg.inv(W[f'{side}_wrist_pitch_cap']) @ W[f'{side}_wrist_pitch_cartridge']        # holder -> cap
        K2 = K - recess.transform(T[:3, :])
        print(f'{rel}: {"ok" if save(K2, out, rel) else "CHECK"}  recess removed {K.volume() - K2.volume():.0f} mm3')
        # ---- wrist roll: floor cut out, lead hole taller
        rel = f'{side}/actuators/wrist_roll/{side}_wrist_roll_cartridge.stl'
        Cr = to_man(trimesh.load(os.path.join(src, rel)))
        cs = servo_outline(Cr, ROLL['z_body'], ROLL['offset'])
        z0, z1 = ROLL['floor']
        cut = cs.extrude(z1 - z0).translate((0, 0, z0))
        H = dict(EC.JOINTS['wrist_roll']['hole'])
        taller = EC.hole_prism(dict(H, z_bottom=H['z_bottom'] + H['h'] - 1.0, h=ROLL['hole_top'] - (H['z_bottom'] + H['h'] - 1.0)),
                               sg * EC.JOINTS['wrist_roll']['y_c'])
        Cr2 = Cr - cut - taller
        print(f'{rel}: {"ok" if save(Cr2, out, rel) else "CHECK"}  floor cut-out + taller lead hole removed {Cr.volume() - Cr2.volume():.0f} mm3')
        T = np.linalg.inv(W[f'{side}_elbow_link']) @ W[f'{side}_wrist_roll_cartridge']                # holder -> forearm
        F = trimesh.load(os.path.join(src, f'{side}/links/{side}_elbow_link.stl'))
        Fm = to_man(F); F2 = Fm - taller.transform(T[:3, :])
        for r in (f'{side}/links/{side}_elbow_link.stl', f'{side}/actuators/elbow/{side}_elbow_link.stl'):
            Fc = trimesh.load(os.path.join(src, r))
            t = to_tri(F2); t.apply_translation(Fc.bounds[0] - F.bounds[0])
            os.makedirs(os.path.dirname(os.path.join(out, r)), exist_ok=True); t.export(os.path.join(out, r))
        print(f'{side} forearm (links + actuators/elbow copy): taller lead hole removed {Fm.volume() - F2.volume():.0f} mm3')


if __name__ == '__main__':
    main()
