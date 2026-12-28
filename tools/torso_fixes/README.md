# Torso fixes

Changes made on top of the torso frame parts in `STL/torso_frame/` (exact mesh booleans; needs numpy, trimesh, manifold3d).

- `shoulder_bolt_access.py <STL/torso_frame> [out_dir]`: a Ø9.6 shaft with a 2 mm tube over each of the 4 M5 frame bolts in each shoulder block, straight up through the dome, like the top panel's. Writes both blocks and their `print/` copies. Run once.
- `esc_bay.py <STL/torso_frame> <out_dir>`: the ESC bay in the stomach. Fan seat and guard in the back panel, vents in the front panel, cable slots in the bottom plate, fan window and Jetson Nano posts on the compute tray, shorter driver tray, and the new `esc_tray`. Writes the parts and their `print/` copies. Run once, on the parts from before this change (git commit `8729d88`). Sizes are at the top.
- `hatch_servo_recess.py <STL/torso_frame> [out_dir]`: a 3 mm recess the shape of the shoulder pitch servo's case on the underside of each shoulder hatch, so a servo taller than the drawing no longer pushes the hatch out. Writes both hatches and their `print/` copies. Run once.
- `battery_pack.py <STL/torso_frame> <out_dir>`: the clip-on battery backpack in `STL/backpack/`, its rails, and the cable hole in the back panel. Sizes are at the top.
