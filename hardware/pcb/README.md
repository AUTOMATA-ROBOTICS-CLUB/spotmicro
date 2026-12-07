# Main board (PCB)

One board that replaces Kubina's printed `Circuitry_Mountingplate_SZBK07`. It has the PCA9685
servo driver and the 5 V supply built in, and sockets for the ESP32-S3 board and the GY-87. The
SZBK07 servo converter stays a module (20 A is too much for a hobby board) and screws onto it.

Status: **v1 laid out and routed, passes KiCad's design checks (DRC); not ordered yet.** Check
the items under [Before ordering](#before-ordering) first.

| File | What it is |
|---|---|
| `make_board.py` | builds the whole board: parts, nets, copper, routing, fabrication files |
| `spotmicro_main.kicad_pcb` | the board, for viewing or editing in KiCad |
| `spotmicro.pretty/` | the custom footprints (ESP32 socket, GY-87 socket, SZBK07 mount) |
| `make_models.py`, `spotmicro.3dshapes/` | simple 3D models of the parts KiCad has none for: ESP32 board, GY-87, SZBK07, XT60, fuse holder |
| `3dmodels/` | the 11 of KiCad's own 3D models the board uses (from its kicad-packages3D library, 9.0.7) |
| `board_3d.jpg`, `board_3d_top.jpg`, `board_top.png` | renders |
| `fab/gerbers_jlcpcb.zip` | gerbers and drill files to upload |
| `fab/bom_jlcpcb.csv`, `fab/cpl_jlcpcb.csv` | parts list and placement for JLCPCB's SMD assembly |
| `fab/hand_soldered.csv` | the through-hole parts you solder yourself, with what to buy |

![The board with its parts, from the front](board_3d.jpg)

| With parts, from above | Top copper and silkscreen |
|---|---|
| ![With parts, from above](board_3d_top.jpg) | ![Top copper and silkscreen](board_top.png) |

The ESP32 board, GY-87 and SZBK07 in the renders are simple box models: right size and
height, not exact. The tallest part is the SZBK07's heatsink, about 32 mm above the board
(37 mm of room).

There is no schematic: the circuit is the part list in `make_board.py` (each part with the net
of each pad), and the table below.

## What's on it

```
                    ┌──────────── panel switch (wired to 2 pads) ────────────┐
2S LiPo ── XT60 ── ATO fuse 15 A ──┘                                        └──┬── SZBK07 in
                                                                               │   SZBK07 out (6.0 V) ── 2 × 1000 µF ── 16 servo headers
                                                                               ├── TPS62130 buck (5.3 V) ── diode ── ESP32 board 5V
                                                                               │                          └───────── GY-87 VCC_IN
                                                                               └── 100k / 33k divider ── GPIO1 (battery voltage)
ESP32 3V3 ── PCA9685 VDD, I2C pull-ups
```

| Block | Parts | Notes |
|---|---|---|
| Battery in | XT60PW-M right-angle male (LCSC C98732) | the battery's female XT60 plugs straight in |
| Fuse | Littelfuse 178.6165.0002 ATO holder, 15 A blade fuse | |
| Switch | 2 large solder pads | the existing 20 A panel toggle; it needs a small printed bracket now that the plate's front frame is gone |
| Servo power | SZBK07 module on M3 standoffs, 4 wire pads (14 AWG) | set to ~6.0 V as before |
| Servo rail | 2 × 1000 µF 10 V electrolytic, wide copper on both layers, 2 oz copper | MG996R stall is ~2.5 A each |
| 5 V logic | TPS62130 buck (C43590), 2.2 µH inductor, 56 k / 10 k feedback: 0.8 × (1 + 56/10) = 5.28 V | keeps working down to an empty 2S pack (100% duty mode) |
| Back-feed diode | Schottky (SOD-123) to the ESP32's 5V pin | stops USB power from flowing back into the buck; leaves ~4.9 V |
| Servo driver | PCA9685PW (C2678753), address 0x40 (A0–A5 to GND) | VDD from ESP32 3V3; 220 Ω in series with each output; EXTCLK to GND |
| Servo headers | 16 × 3-pin (GND, V+, PWM) | channels 0–11 in leg groups, labelled; 12–15 spare |
| Servo enable | PCA9685 OE to **GPIO14**, 10 k pull-up | servos stay limp at power-on until the firmware pulls it low |
| Battery sense | 100 k / 33 k divider + 100 nF to **GPIO1** (ADC1) | 8.4 V full → 2.08 V; after the switch, so it draws nothing when off |
| OLED / I2C header | 4-pin: 3V3, GND, SDA, SCL on the servo bus (21/47) | for the SSD1306 (0x3C) |
| LEDs | 5 V and servo-rail power LEDs | |

## ESP32-S3 board socket

Freenove-style ESP32-S3 WROOM CAM board (ESP32-S3-N16R8 module, two USB-C ports, OV2640 camera).
Photos are in `esp32_pic/`. It plugs into 2 × 20 female headers at 2.54 mm pitch. The rows
measure about **25.4 mm** apart in the photos; this still needs checking with calipers.

| # | Left row | Right row |
|---|---|---|
| 1 | GND | 5V |
| 2 | 19 | 14 (**servo enable**) |
| 3 | 20 | 13 cam |
| 4 | 21 (**servo SDA**) | 12 cam |
| 5 | 47 (**servo SCL**) | 11 cam |
| 6 | 48 | 10 cam |
| 7 | 45 | 9 cam |
| 8 | 0 | 46 |
| 9 | 35 PSRAM | 3 |
| 10 | 36 PSRAM | 8 cam |
| 11 | 37 PSRAM | 18 cam |
| 12 | 38 | 17 cam |
| 13 | 39 | 16 cam |
| 14 | 40 | 15 cam |
| 15 | 41 (**IMU SDA**) | 7 cam |
| 16 | 42 (**IMU SCL**) | 6 cam |
| 17 | 2 | 5 cam |
| 18 | 1 (**battery sense**) | 4 cam |
| 19 | RX | EN |
| 20 | TX | 3V3 |

USB ports at pin 1. The camera's pins (underlined on the board) are not used for anything else:
the camera holds them while it is plugged in. That is why the GY-87 moved from GPIO 11/10 to 41/42.

## GY-87 socket

1 × 8 female header: VCC_IN, 3.3V, GND, SCL, SDA, FSYNC, INTA, DRDY (the usual GY-87 order;
check against the module). VCC_IN from the 5.3 V rail, SDA/SCL to GPIO41/42 with 4.7 k pull-ups.
It sits flat, X arrow forward, right side up, near the body centre and away from the SZBK07 and
buck inductors. The current wiring has it upside down, so the firmware's IMU orientation needs
changing once it moves to the board.

## Shape and mounting

Same outline as the printed plate, which slides into the slots along the chassis sides:

- 106.5 × 150 mm, narrowing to 96.5 mm for the last ~15 mm at each end (front and rear).
- 6 × 3.2 mm holes at x = ±31 mm, y = −65, 0, +65 mm from the centre: the LiPo brackets hang
  from these.
- The plate is 5 mm thick and the slot is ~5.5 mm, so a 1.6 mm board would rattle. A thin printed
  frame (3.4 mm) under the board fills the slot and keeps the battery off the solder joints.
- Clearance: about 37 mm above the board to the top cover (the SZBK07 fitted before).

Layout: power at the front (XT60, fuse, switch pads, buck converter), the SZBK07 on the right
(where Kubina's plate had it), the ESP32 board on the left with its USB end and camera connector
to the front, the GY-87 behind it, and the PCA9685, servo headers and bulk capacitors at the rear.
No copper within 3.8 mm of a screw hole, so a screw head can't touch two nets. The bottom layer is
ground almost everywhere; the servo rail runs along the headers on both layers.

## Firmware changes when the board arrives

- Pull GPIO14 low at startup to enable the servo outputs.
- Read the battery on GPIO1: volts = ADC volts × (100 + 33) / 33.
- Fix the GY-87 orientation (right side up).

## Before ordering

1. **ESP32 row spacing.** Measure the distance between the two pin rows, centre to centre. The
   board uses 25.4 mm (`ESP32_ROW_SPACING` in `make_board.py`), which is estimated from photos.
2. **GY-87 pin order.** Check the labels on the module against `GY87_PINS`.
3. **SZBK07 terminals.** The board has wire pads for IN+ / IN- at the module's front end and
   OUT+ / OUT- at its rear. Check that the wires reach, and check the module's size against the
   outline (46 × 60 mm assumed; the hole spacing, 39 × 53.5 mm, is from Kubina's plate).
4. **Fit in the body.** The XT60 sits at the front edge, facing forward, where Kubina's plate had
   its battery socket. Check that the battery lead and plug clear the front cover.
5. **Printed parts still to make:** the 3.4 mm frame under the board (it fills the chassis slot),
   and a bracket for the toggle switch.

## Rebuilding

Edit `make_board.py`, then run it with KiCad 9's Python (the system `python3` once KiCad is
installed) and [Freerouting](https://github.com/freerouting/freerouting) 2.5.0:

```bash
FREEROUTING_JAR=/path/to/freerouting-2.5.0.jar python3 make_board.py
```

```bash
kicad-cli pcb drc spotmicro_main.kicad_pcb
```

`--no-route` skips routing and the fabrication files (quick placement checks). Freerouting
gives a slightly different result each run, so the script checks each one with KiCad's DRC and
routes again if anything is wrong (up to 5 times). DRC should show only the intended findings:
courtyard overlaps (the servo headers sit 2.54 mm apart, the ESP32 board covers a LiPo bracket
screw) and the XT60's outline running past the front edge (it overhangs).

The 3D models only change if `make_models.py` does (`python3 make_models.py`). To render the
board:

```bash
kicad-cli pcb render -o board_3d.jpg --width 1600 --height 1200 --rotate '-55,0,155' --zoom 0.9 --perspective --quality high --floor spotmicro_main.kicad_pcb
```

```bash
kicad-cli pcb render -o board_3d_top.jpg --width 1100 --height 1500 --zoom 0.95 --quality high spotmicro_main.kicad_pcb
```

## Ordering (JLCPCB)

1. Upload `fab/gerbers_jlcpcb.zip`. Choose 2 layers, 1.6 mm, **2 oz outer copper** (for the servo
   current).
2. Turn on SMD assembly (top side), upload `fab/bom_jlcpcb.csv` and `fab/cpl_jlcpcb.csv`.
3. In the placement preview, check every part's rotation, especially U1 (PCA9685), U2
   (TPS62130), D1 and the LEDs. KiCad and JLCPCB sometimes disagree on a footprint's 0°.
4. The PCA9685 and TPS62130 are "extended" parts (a small fee each), and the PCA9685 has often
   been low on stock: check before ordering. The 22 µF and 10 µF capacitor part numbers were not
   checked against JLCPCB's current library.
5. Solder the parts in `fab/hand_soldered.csv` yourself.
