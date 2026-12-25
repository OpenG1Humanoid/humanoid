import sys, os, numpy as np, trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from popup import *
def run(pp, frame, steps=10):
    pod = pp.pod(); pan = pp.panel(); sv = pp.servo_body(); fr = to_man(frame)
    sg0 = pp.servo_gear()
    print('static: servo vs panel', round((sv ^ pan).volume(), 2), ' servo vs frame', round((sv ^ fr).volume(), 2),
          ' servo gear vs panel', round((sg0 ^ pan).volume(), 2), ' servo gear vs frame', round((sg0 ^ fr).volume(), 2),
          ' pod vs servo body', round((pod ^ sv).volume(), 2))
    for k in range(steps + 1):
        a = OPEN * k / steps
        pa = pod.transform(pp.rot_open(a)); sg = pp.servo_gear_turn(-a)
        print(f'{a:5.1f}  pod vs panel {(pa ^ pan).volume():6.2f}  frame {(pa ^ fr).volume():6.2f}  servo {(pa ^ sv).volume():6.2f}  gears {(pa ^ sg).volume():6.2f}')
if __name__ == '__main__':
    P = trimesh.load(os.path.join(HEAD, 'panel_0_mm.stl')); pp = Popup(P)
    run(pp, trimesh.load(os.path.join(HEAD, 'frame_mm.stl')))
