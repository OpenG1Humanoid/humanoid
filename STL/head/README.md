# OpenG1 head

`frame_mm.stl` is the head frame (dome, neck and the RealSense D455 cradle); `panel_0..4_mm.stl` are the
removable side panels and `brow_left/right_mm.stl` the brows. Millimetres, in the head's own frame;
`robot_assembly.scad` places them on the torso.

## Camera cable

The D455's USB-C port is on the **underside** of the camera, so a straight USB-C plug points straight
down.

- **Plug slots in the cradle floor.** On each side of the tripod boss there is a slot through the cradle
  floor, 16 mm front to back and from 10 mm to 56 mm out from the middle. Whichever side your camera's
  port is on, it sits over one of them and the plug goes straight down through the floor into the open
  space under the cradle. The camera still sits on the tripod boss (9.7 mm above the floor) and is held
  by the 1/4-20 screw; the cradle walls and a strip of floor in front of and behind the slots are kept.
- **Into the neck.** The neck column has a 16 × 12 mm opening (rounded corners) in its front face,
  12–24 mm above the torso, straight into the Ø18 bore that runs down the neck into the torso through
  the head socket. Run the cable back from under the cradle, in through that opening and down the bore.
  A USB-A plug (16 × 8 mm) fits through it, so you can feed the cable from either end.
- The older Ø13 tube from the back of the cradle to the neck is still there, for a right-angle USB-C
  plug lying in the 9.7 mm gap under the camera.

![Head camera cable route](../../Assets/head_camera_cable.png)

`tools/head/camera_cable.py` makes these cuts (on the frame before them, git commit `7aa2f41`):

```
python camera_cable.py /tmp/openg1_7aa2f41/STL/head out_camera_cable
```

Slot and opening sizes are `FLOOR` and `NECK` at the top of the script.

## Smart head panels

`STL/head/smart_head/` has a second set of panels for the same frame: an OLED power display with a
regulator shelf, an 8 × 8 LED matrix, a speaker, a MEMS microphone, an ambient light sensor, power LEDs,
and servo pop-up lights in the two front panels. The panels in this folder stay the default. See
[smart_head/README.md](smart_head/README.md), and set `smart_head = true` in `STL/robot_assembly.scad` to
show them.
