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

## Cyber brain head

![Cyber brain heads](../../Assets/head_cyber_brain.png)

A brain under a clear dome, standing on its brain stem inside a sensor ring, on the standard OpenG1
neck. The brain is the scan `cameras/cyber_brain/source/T1sess1.stl`. There are three versions of the
frame, and one dome that fits all of them:

| File | What it is |
|---|---|
| `cameras/cyber_brain/no_camera/frame_mm.stl` | neck, sensor ring and brain, one print |
| `cameras/cyber_brain/pi_stereo/frame_mm.stl` | the same, with two Raspberry Pi Camera Module pods on the front of the ring, 80 mm apart |
| `cameras/cyber_brain/realsense/frame_mm.stl` | the same, with a RealSense D455 pod on the front of the ring |
| `cameras/cyber_brain/dome_mm.stl` | the dome, a separate print in clear PETG |

- **Neck.** The foot, column, cable bore and four neck screw holes are the stock ones, so it fixes to
  the torso like the other heads (four M3 heat-sets in the neck foot, M3×16 up through the top panel).
  A taper joins the neck to the ring floor. The Ø18 bore opens in the ring floor, in front of the brain stem.
- **Ring.** It is 176 mm across and 40 mm high, with 4 mm walls, on a 4 mm floor. Four bosses inside the top
  take M3 heat-sets for the dome. Six bosses round the band, at the sides and back, take M3 heat-sets from
  outside for extra sensors such as an IMU, distance sensors, microphones or lights.
- **Brain.** The scan is scaled by 1.3 and hollowed: 3 mm walls, with a 45° roof inside. It stands on a Ø14
  post under its brain stem and on two Ø8 posts under the temporal lobes. It is 3.4 mm clear of the dome
  at the closest point, and 22 mm clear of the ring wall.
- **Pi stereo.** Each camera board goes into its pod from the front, connector down, held by four
  M2×6 self-tapping screws into posts behind it. The ribbon goes back through a channel into the ring,
  across the floor and down the neck bore. A Raspberry Pi 5 runs both cameras.
- **RealSense.** The D455 slides into its pod from the front. A 1/4-20 × 3/8" screw goes up through the pod floor into its
  tripod thread. The pod floor is open underneath, so you can reach it. There is an opening at each end of the pod's back
  wall. Use a right-angle USB-C plug pointing back, through the opening at the camera's USB end into the ring, then take the cable down the neck bore.
- **Dome.** It is 176 × 176 × 102 mm with a 2 mm wall and a 3 mm flange. Four **M3×8** screws hold the flange
  to the heat-sets in the top of the ring.

**Printing.** The frame is 188 × 176 × 198 mm, so it fits a 220 × 220 × 250 mm bed. Print it upright on the
neck foot. The brain overhangs the ring floor, so it needs supports underneath. Print the dome flange down
in clear PETG, with 2 walls and no infill, to keep it as clear as possible.

Regenerate everything with:

```
python tools/head/cyber_brain.py STL/head STL/head/cameras/cyber_brain/source/T1sess1.stl STL/head/cameras/cyber_brain
python tools/head/neck_screws.py STL/head/cameras/cyber_brain/*/frame_mm.stl
```

The ring, brain, camera and dome sizes are at the top of `cyber_brain.py`. It uses the hollowing from
`skull_head.py`.
