# OpenG1 smart head

A full set of head panels with displays, sensors and pop-up lights. They fit the same frame, brows and
screws as the standard panels in `STL/head/`, which are still the default. To build the smart head, print
the panels from this folder instead. In `robot_assembly.scad`, set `smart_head = true` (with
`show_head = true`) to see it.

![Smart head, lights shut and open](../../../Assets/smart_head_overview.png)

| Panel | Where | What's on it |
|---|---|---|
| `panel_0_mm.stl` | front left | pop-up light (flap, 4 × 5 mm LEDs, MG92B) |
| `panel_4_mm.stl` | front right | pop-up light, mirror image of the left one |
| `panel_1_mm.stl` | back left | 0.96" OLED (volts and amps), 2 power LEDs, shelf inside for the LM2596 regulator and a current sensor |
| `panel_3_mm.stl` | back right | 8 × 8 LED matrix, 1 power LED |
| `panel_2_mm.stl` | back | 28 mm speaker, MEMS microphone, ambient light sensor, 2 power LEDs |

The other files are the small printed parts that go with them: two flaps, two servo gears, four straps and a
speaker ring.

## Pop-up lights (front panels)

![Pop-up light](../../../Assets/smart_head_popup.png)

Near the front of each front panel is a 19.5 × 26 mm flap.
- **How it opens.** The flap is hinged along its top edge on an axis just behind the panel. It swings out
  and up through 90° like a visor, bottom edge first. The top edge of the opening is curved round the hinge
  axis, so the flap turns inside the panel with a 0.5 mm gap and never catches on it.
- **The lights.** Behind the flap is an LED block with 4 × 5 mm LEDs in its front end. Shut, the block is
  inside the head. Open, it hangs under the flap, outside the head. The LED holes are angled so the beams
  point straight forward, beside the camera and outside its view.
- **Drive.** An MG92B sits further back inside the panel. It turns the flap through a pair of 12-tooth
  module-1 gears, 1:1: one on the servo horn (`popup_servo_gear_*`), one on the back end of the flap. The
  servo turns 90° the opposite way to the flap.
- **Axle.** The flap turns on two M3×10 screws on its hinge axis. They pass through Ø3.3 holes in two
  brackets on the panel and screw into Ø2.5 holes in the flap.

Checked through the whole 90°: the flap, its gear, the servo and the servo gear don't touch the panel, the
frame, the brows or each other, and the gears stay in mesh with about 1.5° of backlash. The servo, with its
gear on, slides into its bracket sideways (from deeper in the head) straight into mesh, without touching
anything.

**Fitting a pop-up light**
1. **Gear.** Trim the servo's cross horn arms to 5.5 mm from the centre. Glue the horn (epoxy) into the
   pocket in the back of `popup_servo_gear`, flat face first.
2. **LEDs.** Put the 4 LEDs into the flap's block from the open cavity behind it, dome first, until each
   flange stops against the front wall. Glue them and solder the leads. Bring the wires out of the cavity
   with a loose loop, because the flap turns 90°.
3. **Flap.** Set the flap in its opening from inside the head. Fit the two M3×10 axle screws, one through
   each bracket. Check the flap swings freely.
4. **Servo.** Turn the servo to the "shut" end of its travel. Push the gear onto the spline and fit the horn
   screw through the hole in the middle of the gear.
5. **Mesh.** Slide the servo into its bracket's U-slot from the inside, so the gears mesh as it goes home.
   Screw both ears down with M2×6 self-tappers. The
   bracket's pilots are slots, so ear-hole spacings from 27.6 to 28.8 mm all fit.

## Back left: OLED and regulator shelf

- **OLED.** A 0.96" SSD1306 module sits in a pocket behind a 24 × 14 mm window. Its glass is 3.5 mm under
  the panel's surface at the middle, so the curved panel still covers its edges.
  - The window is set 2.2 mm off the module's centre to sit over the display's active area. If your
    module's glass sits differently, change `offset` for the OLED in `tools/smart_head/panels.py`.
  - A strap (`oled_strap`) across the back holds the board, with 2 × M2×5 into bosses either side. This
    works whatever the board's own hole pattern is.
- **Power LEDs.** Two 3 mm LEDs sit beside the OLED, for example input power and 5 V out. Each goes in
  from behind until its flange stops, so the dome ends about flush.
- **Shelf.** A 56 × 48 mm shelf, 3 mm thick, sticks into the head from the panel's bottom edge, with two
  gussets.
  - It has two zones of raised rails, 3 mm high, so solder joints clear the shelf. Each zone has a pair of
    6.5 mm slots running into the head.
  - First zone: the **LM2596** regulator. The slots are 14.4 mm apart.
  - Second zone: a small **current sensor** such as an INA219. The slots are 17 mm apart.
  - Use M3×12 (or M2.5) screws with a washer on each side and a nut underneath. A screw can sit anywhere
    along its slot and about 1.7 mm either way across it, so the boards' holes don't have to match a fixed
    pattern.
  - The OLED reads volts and amps from the current sensor over I²C.

## Back right: 8 × 8 matrix

- **Matrix.** The MAX7219 module's 32 × 32 mm matrix (1088AS) sits in a square socket behind a 31.2 mm
  window. Its face is 3.75 mm under the panel's surface at the middle, which keeps the curved panel over all
  four edges.
- **Strap.** `matrix_strap` runs up and down across the back of the PCB, with 2 × M2×6 into bosses above and
  below. Both module types fit: the 32 × 32 SMD board, or the 50 × 32 kit board whose extra length sticks
  out to the side.
- **Power LED.** One 3 mm LED.

## Back: speaker, microphone, light sensor

- **Speaker.** A 28 mm speaker goes in a Ø28.4 pocket behind a Ø23 grille. The `speaker_ring` presses on
  its rim, with 2 × M2×5 into bosses above and below. It needs an amplifier, such as a MAX98357A I²S board.
  That amplifier has no mount here: stick it inside with foam tape, or on the shelf.
- **Microphone.** An INMP441 I²S MEMS microphone board (14 × 14 mm) goes in a pocket. It faces the panel
  with its bottom port (the side with the hole) over a 7-hole port in the panel. `mic_strap` holds it with
  2 × M2×4. A thin foam ring between the board and the panel stops sound leaking round it.
- **Light sensor.** A BH1750 board (GY-302, 18.5 × 13.9 mm) sits behind an 8 × 4.5 mm slot, with a recess
  for the chip. `light_strap` holds it with 2 × M2×4.
- **Power LEDs.** Two 3 mm LEDs.

## Parts for one head

| Item | Qty | Where |
|---|---|---|
| TowerPro MG92B (or 23 × 12 micro servo) | 2 | Pop-up lights |
| 5 mm LED (+ resistor) | 8 | Pop-up lights, 4 each |
| 3 mm LED (+ resistor) | 5 | Power LEDs: back left 2, back 2, back right 1 |
| 0.96" SSD1306 OLED, I²C | 1 | Back left |
| LM2596 buck regulator module | 1 | Shelf |
| INA219 (or similar) current sensor | 1 | Shelf |
| MAX7219 8 × 8 matrix module (32 mm 1088AS) | 1 | Back right |
| 28 mm speaker, 8 Ω | 1 | Back |
| MAX98357A I²S amplifier (or similar) | 1 | Inside, foam tape |
| INMP441 I²S MEMS microphone board | 1 | Back |
| BH1750 light sensor (GY-302) | 1 | Back |
| M3×10 socket head | 4 | Flap axles, 2 per flap |
| M2×6 self-tapping | 4 | Pop-up servo ears |
| M3×12 + 2 washers + nut | 4 | Shelf boards (or M2.5 for small boards) |
| M2×6 self-tapping | 2 | Matrix strap |
| M2×5 self-tapping | 4 | OLED strap, speaker ring |
| M2×4 self-tapping | 4 | Microphone strap, light sensor strap |
| Epoxy | | Servo horn into the servo gear |

The OLED, current sensor and light sensor share one I²C bus (usual addresses 0x3C, 0x40, 0x23). The matrix
is on SPI, and the microphone and the amplifier are on I²S. All of it can run from one ESP32-S3 or from the
head's Raspberry Pi.

## Printing

- **Panels:** the same way as the standard panels. The pads, bosses, brackets and the shelf are all on the
  inside.
- **Flaps:** on their flat front end, the face with the LEDs.
- **Gears, straps and the speaker ring:** flat as they are. The panels, flaps and gears are in the head frame,
  already in place, like the standard panels; the straps and the ring are flat at the origin.
- **Checks.** Every part was checked watertight, a single body, and not touching the frame, the brows or any
  other part. Each strap's pilot hole stops 1.2 mm short of the outside of the panel.

## Regenerating

```
python tools/smart_head/build_all.py
```

It builds every part from the standard panels in `STL/head/`, runs the pop-up checks, and writes this
folder. Positions and sizes are at the top of the scripts:
- `tools/smart_head/popup.py`: opening, hinge, gears, servo, LED block.
- `tools/smart_head/panels.py`: OLED, matrix, speaker, microphone, light sensor, LEDs, shelf.

It needs numpy, trimesh and manifold3d.
