# Clip-on battery backpack

![Backpack on the robot, and the two rails with it taken off](../../Assets/backpack_on_robot.png)

Optional. It holds two 6S LiPos, a battery management board (BMS) and two LED charge bars. Without it, the torso just has
two rails on its back, and the same plug takes a mains supply.

**Animated build guide with a wiring diagram:** [open3dhumanoid.github.io/guides/battery.html](https://open3dhumanoid.github.io/guides/battery.html)

It hangs on four hooks and locks with the two orange clips:
- **On:** hold it flat against the rails about 10 mm high, then let it drop. Both clips click.
- **Off:** pull both clip tabs outwards, lift 10 mm, pull it straight back.

## Parts

| Print | Qty | How (files in `print/` are already turned) |
|---|---|---|
| `fit_test_pack_corner_L` | 1 | **Print first**, with `pack_rail_L` and `pack_clip_L`. Check that it hooks on, drops and clicks |
| `pack_rail_L`, `pack_rail_R` | 1 each | On their side, no supports, 5 walls, 40 % infill |
| `pack_clip_L`, `pack_clip_R` | 1 each | On edge, 100 % infill, 8 mm brim |
| `pack_body` | 1 | Front face down, 4 walls. Let the slicer bridge the strap recesses and hook pockets |
| `pack_cover` | 1 | Back face down, no supports |
| `pack_handle` | 1 | Flat, 5 walls |
| `pack_bms_clip_x4` | 4 | Flat |
| `pack_led_diffuser_x2` | 2 | Flat, white or clear, 0.8 mm |

Use **PETG** (or ASA), not PLA: the clips have to flex and the pack gets warm. Everything fits a 220 × 220 mm bed.

**On the torso:** nothing has to be reprinted. The rails use the four bolts that already hold the back panel. The power
cable needs one 16 mm hole in the back panel, on the centre line, 42 mm below the line between the two upper bolts. Drill it,
or print the new `torso_frame/back_panel.stl`, which only adds that hole and two zip-tie slots.

### Hardware
- 4 × M5×30 socket head, in place of the back panel's four bolts, into the same T-nuts
- 18 × M3 heat-set inserts (Ø4.0 hole): 6 for the clips, 4 for the cover, 4 for the BMS clips, 4 in the handle
- 6 × M3×8 countersunk (clips), 4 × M3×8 (cover), 4 × M3×8 (BMS clips), 4 × M3×8 countersunk (handle, from inside)
- 2 × 25 mm velcro battery straps, 3–5 mm foam sheet

## Electronics

![Inside: batteries, BMS in the cover, and a side section](../../Assets/backpack_inside.png)

The B-G431B-ESC1 takes 6S at most (25.2 V full), so the packs go in **parallel**: the voltage stays 6S and the capacity and
current double. **Never put them in series.**

| Part | Choice | Why |
|---|---|---|
| Batteries | 2 identical 6S 5000 mAh, up to 158 × 51 × 57 mm each | 10 Ah, about 220 Wh. Same make, age and charge |
| BMS | **JK-B1A8S10P** (JIKONG, 4S–8S, 100 A, 200 A peak) | Watches every cell, balances at 1 A, cuts off on low cell, over-current, short circuit and heat |
| Fuses | 1 × 60 A MAXI per pack, on its + lead | If one pack shorts, the other can't feed it |
| Balance leads | 2 A resettable fuse (PTC) in each of the 7 wires of both packs, then joined | If a main fuse blows, the thin balance wires don't end up carrying the robot |
| Output | XT90-S (anti-spark) on the pack, XT90 on the robot | The ESCs' capacitors would arc on a plain plug |
| LED bars | 2 × 8-LED WS2812 sticks, 51.1 × 10.2 mm (Adafruit NeoPixel Stick) | |
| LED controller | ESP32-S3 board and a small 5 V buck converter rated 30 V or more | Reads the BMS over Bluetooth |

RC parallel charging boards also join LiPos with fuses, but they are rated for about 35–40 A of charging, and at about
150 mm wide they don't fit.

### Wiring
```
pack 1 + --[60 A]--+                          pack 1 - --+
pack 2 + --[60 A]--+--> XT90-S +              pack 2 - --+--> BMS B-      BMS P- --> XT90-S -
                   +--> BMS B+ / power
                   +--> 5 V buck +            buck -, ESP32 GND, LED GND --> BMS P-  (never B-)

balance leads (each wire through its PTC): cell 0..6 of pack 1 joined to cell 0..6 of pack 2 --> BMS B0..B6
```
- 10 AWG silicone wire for the battery, BMS and output leads.
- Check the BMS's own pinout for how to wire 6 cells on an 8-cell board, and measure every balance wire before plugging it in.
- **The BMS switches the negative.** Anything on the robot side must use P-. A wired UART from the BMS to the ESP32 or Jetson
  would join B- to P- and bypass the protection, which is why the ESP32 uses Bluetooth.
- The output lead leaves through the slot in the bottom, with a zip tie through the two small slots next to it.
- The 16 mm hole in the side is for the BMS on/off button. Check yours: open it up or sleeve it if it's another size.
- Before joining the packs, charge both fully and check they are within 0.05 V. Joining packs at different charge can push a
  very large current from one into the other.

### BMS settings (JK app)
The board may arrive set for LiFePO4, which is wrong for LiPo. Set these **before** connecting the robot:

| Setting | Value |
|---|---|
| Battery type / cells / capacity | Li-ion (ternary) / 6 / 10 Ah |
| Cell over-voltage, recovery | 4.20 V, 4.15 V |
| Cell under-voltage, recovery | 3.10 V, 3.50 V |
| Discharge over-current | 80 A, 5 s to start with. Lower it once you've measured what the robot draws |
| Charge over-current | 10 A |
| Balance trigger | 0.01 V, starting at 3.9 V |

**The BMS cut-off is the last resort:** when it trips, the motors lose power and the robot falls. The LED warning comes earlier
(3.5 V) so the robot can sit down first.

### LED bars
`tools/backpack_leds/backpack.yaml` is an ESPHome config for the ESP32. Set `bms_mac` to your BMS's Bluetooth address (the JK
app shows it), then:
```
pip install esphome
esphome run backpack.yaml
```

| Bars | Means |
|---|---|
| Green / amber / red | Over 50 % / 25–50 % / under 25 %, one segment per 12.5 % |
| Flashing amber | A cell has been under 3.5 V for 5 s: sit down and stop |
| Whole bar flashing red | A cell is under 3.35 V: unplug now |
| Moving blue dot | No data from the BMS. The phone app may be connected; it can only talk to one at a time |

The two warnings stay on until the pack is switched off. Once a second the ESP32 also prints a line such as
`state=OK soc=82 volts=24.10 amps=6.3 cell_min=4.012 cell_max=4.018` on its USB port, so the Jetson can sit the robot down itself.

### Charging
Take the pack off the robot. Charge through the XT90 with a 25.2 V Li-ion (CC/CV) charger at 5–10 A; the BMS balances. Or open the
cover and use a balance charger. Don't leave it alone while charging, and stand it on something that can't burn.
If the charger is adjustable, stop at 24.6 V (4.1 V a cell): a brimming pack can't absorb the motors' braking current, and the BMS may cut out.

### Mains instead
Put an XT90-S on the supply's lead and plug it into the same connector on the robot. With one connector, both can't be on at once.
- 24 V supply with adjustable output, 30 A or more, turned down to **23 V**.
- Motors push power back when they brake. A battery absorbs that; most mains supplies can't, so the voltage jumps, and 6S is already
  close to the ESC's limit. Put a **regen clamp** (such as ODrive's, which acts about 2.5 V above the supply) in the mains lead.

## Putting it together
1. Heat inserts in, then the clips and the handle.
2. Rails: take out the back panel's four bolts one at a time and refit them through the rails with the M5×30.
3. Foam on the inside of the front wall. Batteries in with their leads **down** through the shelf, one strap round both at each height.
4. Fuses, BMS cables, buck and ESP32 go in the bay at the bottom (about 130 × 38 × 60 mm).
5. LED diffusers and sticks into the frames on the cover's slanted edges, LED 1 at the bottom. Fix with a dab of hot glue.
6. BMS flat on the cover's ribs, heatsink towards the vents, held by the four small clips. Foam between it and the batteries.
7. Hook the cover's top edge under the body's top wall, then 4 screws.

## Checked in CAD
- Goes on and comes off without touching anything but the clips. The barbs catch 2.4 mm; the pack can lift 0.4 mm before they stop it.
- 27 mm to the head, 21 mm while lifting it off. It covers the top half of the fan guard, with a 23 mm gap for the air to get out.
- **Arms:** a hanging arm is 35 mm away. Swinging straight back, the arm gets within 3 mm of the pack at about 70° and would hit it up
  to about 130°. With the shoulder rolled 10° outwards it clears all the way round. Limit shoulder pitch in software when the pack is on.
- **Weight:** about 2.6 kg, centred about 125 mm behind the torso's axis. Add it to the simulator and balance controller.

**Not tested:** nothing has been printed or loaded. The BMS size (154 × 107 × 17.6 mm) comes from a reseller's manual, and sellers quote
different ones, so **measure yours before printing the cover**. The LED config passes ESPHome's check but hasn't been compiled or run.

A hard fall onto the back lands on the batteries. If that happens, take the pack off, move it outside and check for swelling before using
it again.

## Changing sizes
```
cd tools/torso_fixes
python battery_pack.py ../../STL/torso_frame out
```
Battery, BMS, hook, clip and LED sizes are at the top. It needs numpy, trimesh, manifold3d and rtree.
