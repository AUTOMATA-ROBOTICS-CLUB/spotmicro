"""Builds the SpotMicro main board (KiCad 9) from this script.

The board replaces Kubina's printed circuitry plate: same outline and holes. It carries the
PCA9685 servo driver, a 5 V buck converter, the battery input (XT60, fuse, switch pads) and
sockets for the ESP32-S3 board and the GY-87. See README.md for the circuit.

Steps:
  1. place the parts and give every pad its net
  2. draw the power copper (zones) and the buck converter's short tracks
  3. route the signals with Freerouting
  4. fill the zones, save, and write the JLCPCB files (gerbers, drill, BOM, placement)

Run from this folder with KiCad's Python (the system python3 once KiCad is installed):
  FREEROUTING_JAR=/path/to/freerouting-2.5.0.jar python3 make_board.py

Coordinates are in mm from the board centre, seen from the top: x to the robot's right,
y to its rear. (KiCad's y also points down the screen, so the front is at the top.)
"""

import csv
import json
import math
import os
import shutil
import subprocess
import sys

import pcbnew
from pcbnew import FromMM, ToMM, VECTOR2I

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD_FILE = os.path.join(HERE, "spotmicro_main.kicad_pcb")
FAB_DIR = os.path.join(HERE, "fab")
LOCAL_LIB = os.path.join(HERE, "spotmicro.pretty")
KICAD_LIBS = "/usr/share/kicad/footprints"
# 3D models: the few of KiCad's this board uses, copied from its kicad-packages3D library
# (9.0.7) into 3dmodels/ so the 3D view works without the 4.7 GB package, and simple ones
# drawn by make_models.py for the parts KiCad has none for.
KICAD_MODELS = os.path.join(HERE, "3dmodels")
OWN_MODELS = "${KIPRJMOD}/spotmicro.3dshapes"
MODEL_SUBSTITUTES = {
    "AMASS_XT60PW-M_1x02_P7.20mm_Horizontal": OWN_MODELS + "/xt60pw_m.wrl",
    "FuseHolder_Blade_ATO_Littelfuse_FLR_178.6165": OWN_MODELS + "/ato_fuse_holder.wrl",
    # Same package; KiCad's model has a 1.7 mm pad instead of 1.68 mm.
    "VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm":
        "${KIPRJMOD}/3dmodels/Package_DFN_QFN.3dshapes/QFN-16-1EP_3x3mm_P0.5mm_EP1.7x1.7mm.step",
}

# Where the board centre sits on KiCad's page.
PAGE_X, PAGE_Y = 150.0, 110.0

# ---- Measurements ----------------------------------------------------------------------------

# Kubina's plate: 106.5 mm wide where it slides into the chassis sides, 96.5 mm at the ends.
PLATE_WIDTH = 106.5
PLATE_END_WIDTH = 96.5
PLATE_LENGTH = 150.0
PLATE_WIDE_HALF_LENGTH = 59.5  # the wide part runs from y = -59.5 to +59.5
# The outer 5 mm on each long side sits in the chassis slot: no parts there.
SLOT_DEPTH = 5.0

# Holes the LiPo brackets hang from (Kubina's plate has the same six).
BRACKET_HOLES = [(x, y) for x in (-31.0, 31.0) for y in (-65.0, 0.0, 65.0)]

# Freenove-style ESP32-S3 WROOM CAM board: 2 x 20 pins, 2.54 mm pitch. The row spacing is
# measured from photos; check it with calipers before ordering.
ESP32_ROW_SPACING = 25.4
ESP32_LEFT_PINS = ["GND", "19", "20", "21", "47", "48", "45", "0", "35", "36",
                   "37", "38", "39", "40", "41", "42", "2", "1", "RX", "TX"]
ESP32_RIGHT_PINS = ["5V", "14", "13", "12", "11", "10", "9", "46", "3", "8",
                    "18", "17", "16", "15", "7", "6", "5", "4", "EN", "3V3"]

# GY-87 (MPU6050 + HMC5883L + BMP180): 1 x 8 pins along its 21.2 mm edge.
GY87_PINS = ["VCC_IN", "3.3V", "GND", "SCL", "SDA", "FSYNC", "INTA", "DRDY"]
GY87_SIZE = (21.2, 16.8)

# SZBK07 20 A buck module: its four mounting holes (same spacing as on Kubina's plate).
SZBK07_HOLE_SPACING = (39.0, 53.5)
SZBK07_SIZE = (46.0, 60.0)
# JLCPCB's smallest track for 2 oz copper.
MIN_TRACK = 0.2
# Copper-free circle round each screw hole: an M3 head with a washer is 7 mm across.
SCREW_KEEPOUT_RADIUS = 3.8

# ---- Servo headers ---------------------------------------------------------------------------

# One 3-pin header per PCA9685 channel: signal nearest the chip, then V+, then GND (the
# servo plug's orange, red, brown). Channels 0-11 in groups of three per leg (same order as
# robot_config.h), with a one-pitch gap between groups; 12-15 are spares.
SERVO_GROUPS = [("FL", [0, 1, 2]), ("FR", [3, 4, 5]), ("RL", [6, 7, 8]),
                ("RR", [9, 10, 11]), ("SPARE", [12, 13, 14, 15])]
JOINT_NAMES = ["hip", "fem", "knee"]
HEADER_PITCH = 2.54
HEADER_SIGNAL_Y = 60.0  # the row nearest the PCA9685
SERIES_RESISTOR_Y = 55.0


def header_x(channel):
    """x of a channel's header: 20 positions (16 headers + 4 gaps) centred on the board."""
    group = next(g for g, (_, chans) in enumerate(SERVO_GROUPS) if channel in chans)
    slot = channel + group
    return (slot - 9.5) * HEADER_PITCH


# ---- Parts -----------------------------------------------------------------------------------
#
# Each part: reference, footprint ("Library:Name"), value, LCSC part (for JLCPCB assembly; ""
# = soldered by hand), position (x, y), rotation (degrees) and the net of each pad number.

GND = "GND"
PARTS = []


def part(ref, footprint, value, lcsc, x, y, rotation, nets):
    PARTS.append(dict(ref=ref, footprint=footprint, value=value, lcsc=lcsc, x=x, y=y,
                      rotation=rotation, nets=nets))


# -- Battery in: XT60 -> fuse -> switch (off board, wired to two pads) --
part("J1", "Connector_AMASS:AMASS_XT60PW-M_1x02_P7.20mm_Horizontal", "XT60PW-M battery", "",
     -5.0, -58.6, 0, {"1": GND, "2": "VBAT"})
part("F1", "Fuse:FuseHolder_Blade_ATO_Littelfuse_FLR_178.6165", "ATO fuse 15A", "",
     12.0, -55.0, 0, {"1": "VBAT", "2": "VBAT_FUSED"})
part("J2", "Connector_Wire:SolderWire-2sqmm_1x01_D2mm_OD3.9mm", "SWITCH", "",
     38.0, -54.0, 0, {"1": "VBAT_FUSED"})
part("J3", "Connector_Wire:SolderWire-2sqmm_1x01_D2mm_OD3.9mm", "SWITCH", "",
     38.0, -45.0, 0, {"1": "VSW"})

# -- Servo power: SZBK07 module on standoffs, wired to four pads --
SZBK07_CENTRE = (19.5, 2.75)
part("J4", "Connector_Wire:SolderWire-2sqmm_1x01_D2mm_OD3.9mm", "SZBK07 IN+", "",
     39.0, -31.5, 0, {"1": "VSW"})
part("J5", "Connector_Wire:SolderWire-2sqmm_1x01_D2mm_OD3.9mm", "SZBK07 IN-", "",
     29.0, -31.5, 0, {"1": GND})
part("J6", "Connector_Wire:SolderWire-2sqmm_1x01_D2mm_OD3.9mm", "SZBK07 OUT+", "",
     38.0, 38.0, 0, {"1": "SERVO_V+"})
part("J7", "Connector_Wire:SolderWire-2sqmm_1x01_D2mm_OD3.9mm", "SZBK07 OUT-", "",
     30.0, 38.0, 0, {"1": GND})
# Radial capacitors: pad 1 (+) is 2.5 mm left of the can's centre.
part("C11", "Capacitor_THT:CP_Radial_D10.0mm_P5.00mm", "1000uF 10V", "",
     29.0, 47.0, 0, {"1": "SERVO_V+", "2": GND})
part("C12", "Capacitor_THT:CP_Radial_D10.0mm_P5.00mm", "1000uF 10V", "",
     39.5, 47.0, 0, {"1": "SERVO_V+", "2": GND})
part("R4", "Resistor_SMD:R_0603_1608Metric", "2.2k", "C4190", 40.0, 55.5, 0,
     {"1": "SERVO_V+", "2": "LED_SERVO"})
part("D3", "LED_SMD:LED_0603_1608Metric", "red", "C2286", 43.6, 55.5, 180,
     {"1": GND, "2": "LED_SERVO"})

# -- 5 V logic supply: TPS62130 buck set to 5.28 V (0.8 V x (1 + 56k / 10k)) --
#
# Laid out round the chip (pins 1-3 SW on the left, 10-12 VIN on the right, 13 EN and 14 VOS
# on top, 5 FB and 9 SS at the bottom corners): input capacitors on the right, inductor and
# output capacitors on the left, feedback and soft-start parts below. Rotations: 90 turns a
# part's pad 2 up, 270 turns pad 1 up, 180 swaps its pads left to right.
BUCK = (16.0, -42.0)  # the TPS62130's centre
bx, by = BUCK
part("U2", "Package_DFN_QFN:VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm", "TPS62130RGTR", "C43590",
     bx, by, 0,
     {"1": "SW", "2": "SW", "3": "SW", "5": "FB", "6": GND, "7": GND, "8": GND,
      "9": "SS", "10": "VSW", "11": "VSW", "12": "VSW", "13": "VSW", "14": "+5V3",
      "15": GND, "16": GND, "17": GND})
part("L1", "Inductor_SMD:L_Sunlord_SWPA4030S", "2.2uH", "C36409", bx - 5.0, by - 0.25, 0,
     {"1": "+5V3", "2": "SW"})
part("C1", "Capacitor_SMD:C_0805_2012Metric", "10uF 25V", "C15850", bx + 3.9, by - 1.2, 180,
     {"1": GND, "2": "VSW"})
part("C2", "Capacitor_SMD:C_0805_2012Metric", "10uF 25V", "C15850", bx + 3.9, by - 3.4, 180,
     {"1": GND, "2": "VSW"})
part("C3", "Capacitor_SMD:C_0603_1608Metric", "100nF", "C14663", bx + 3.9, by - 5.4, 180,
     {"1": "VSW", "2": GND})
part("C4", "Capacitor_SMD:C_0603_1608Metric", "3.3nF", "C1613", bx + 2.95, by + 2.7, 270,
     {"1": "SS", "2": GND})
part("C5", "Capacitor_SMD:C_0805_2012Metric", "22uF 25V", "C45783", bx - 7.2, by - 4.3, 0,
     {"1": "+5V3", "2": GND})
part("C6", "Capacitor_SMD:C_0805_2012Metric", "22uF 25V", "C45783", bx - 3.2, by - 4.3, 0,
     {"1": "+5V3", "2": GND})
part("R1", "Resistor_SMD:R_0603_1608Metric", "56k", "C23206", bx - 3.0, by + 2.775, 0,
     {"1": "+5V3", "2": "FB"})
part("R2", "Resistor_SMD:R_0603_1608Metric", "10k", "C25804", bx - 0.75, by + 3.75, 270,
     {"1": "FB", "2": GND})
# Keeps USB power (from the ESP32 board) out of the buck; leaves ~4.9 V for the ESP32.
part("D1", "Diode_SMD:D_SOD-123", "B5819W", "C8598", bx - 8.5, by + 4.0, 90,
     {"1": "+5V_ESP", "2": "+5V3"})
part("C7", "Capacitor_SMD:C_0805_2012Metric", "10uF 25V", "C15850", bx - 8.5, by + 8.2, 270,
     {"1": "+5V_ESP", "2": GND})
part("R3", "Resistor_SMD:R_0603_1608Metric", "1k", "C21190", bx - 11.4, by - 4.3, 180,
     {"1": "+5V3", "2": "LED_5V"})
part("D2", "LED_SMD:LED_0603_1608Metric", "green", "C72043", bx - 14.4, by - 4.3, 0,
     {"1": GND, "2": "LED_5V"})

# -- Battery voltage sense: 8.4 V full -> 8.4 x 33 / 133 = 2.08 V on GPIO1 --
part("R10", "Resistor_SMD:R_0603_1608Metric", "100k", "C25803", bx + 8.5, by, 270,
     {"1": "VSW", "2": "VBAT_SENSE"})
part("R11", "Resistor_SMD:R_0603_1608Metric", "33k", "C4216", bx + 8.5, by + 3.2, 270,
     {"1": "VBAT_SENSE", "2": GND})
part("C10", "Capacitor_SMD:C_0603_1608Metric", "100nF", "C14663", bx + 6.6, by + 3.2, 270,
     {"1": "VBAT_SENSE", "2": GND})

# -- ESP32-S3 board socket (USB end to the front) --
ESP32_PIN1 = (-40.4, -36.0)  # left row, pin 1 (GND)
ESP32_NETS = {"GND": GND, "21": "SDA", "47": "SCL", "41": "IMU_SDA", "42": "IMU_SCL",
              "1": "VBAT_SENSE", "5V": "+5V_ESP", "14": "SERVO_OE", "3V3": "+3V3"}
esp_nets = {}
for row, pins in (("L", ESP32_LEFT_PINS), ("R", ESP32_RIGHT_PINS)):
    for i, name in enumerate(pins):
        if name in ESP32_NETS:
            esp_nets[f"{row}{i + 1}"] = ESP32_NETS[name]
part("U3", "spotmicro:ESP32-S3_WROOM_CAM_Socket", "ESP32-S3 WROOM CAM", "",
     ESP32_PIN1[0], ESP32_PIN1[1], 0, esp_nets)
part("C13", "Capacitor_SMD:C_0603_1608Metric", "100nF", "C14663", -12.0, 12.0, 90,
     {"1": "+3V3", "2": GND})

# -- GY-87 socket (behind the ESP32; X arrow to the front) --
part("U4", "spotmicro:GY-87_Socket", "GY-87", "", -38.5, 30.0, 0,
     {"1": "+5V_ESP", "3": GND, "4": "IMU_SCL", "5": "IMU_SDA"})
part("R7", "Resistor_SMD:R_0603_1608Metric", "4.7k", "C23162", -15.5, 28.0, 0,
     {"1": "+3V3", "2": "IMU_SDA"})
part("R8", "Resistor_SMD:R_0603_1608Metric", "4.7k", "C23162", -15.5, 30.0, 0,
     {"1": "+3V3", "2": "IMU_SCL"})

# -- OLED / spare I2C header on the servo bus (SSD1306 order: GND VCC SCL SDA) --
part("J8", "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical", "OLED I2C", "",
     -44.0, 28.0, 0, {"1": GND, "2": "+3V3", "3": "SCL", "4": "SDA"})

# -- PCA9685 servo driver, address 0x40 --
pca_nets = {"1": GND, "2": GND, "3": GND, "4": GND, "5": GND, "24": GND, "25": GND,
            "14": GND, "28": "+3V3", "26": "SCL", "27": "SDA", "23": "SERVO_OE"}
for channel in range(16):
    pin = 6 + channel if channel < 8 else 7 + channel  # LED0-7 = pins 6-13, LED8-15 = 15-22
    pca_nets[str(pin)] = f"PWM{channel}"
part("U1", "Package_SO:TSSOP-28_4.4x9.7mm_P0.65mm", "PCA9685PW", "C2678753", 0.0, 42.0, 0,
     pca_nets)
part("C8", "Capacitor_SMD:C_0603_1608Metric", "100nF", "C14663", 5.2, 36.0, 0,
     {"1": "+3V3", "2": GND})
part("C9", "Capacitor_SMD:C_0805_2012Metric", "10uF 25V", "C15850", 9.0, 36.0, 0,
     {"1": "+3V3", "2": GND})
part("R5", "Resistor_SMD:R_0603_1608Metric", "4.7k", "C23162", -7.0, 36.0, 0,
     {"1": "+3V3", "2": "SDA"})
part("R6", "Resistor_SMD:R_0603_1608Metric", "4.7k", "C23162", -7.0, 38.0, 0,
     {"1": "+3V3", "2": "SCL"})
# Servos stay limp at power-on until the firmware pulls GPIO14 low.
part("R9", "Resistor_SMD:R_0603_1608Metric", "10k", "C25804", 7.0, 47.0, 0,
     {"1": "+3V3", "2": "SERVO_OE"})

for name, channels in SERVO_GROUPS:
    for channel in channels:
        x = header_x(channel)
        part(f"R{20 + channel}", "Resistor_SMD:R_0603_1608Metric", "220", "C22962",
             x, SERIES_RESISTOR_Y, 90, {"1": f"PWM{channel}", "2": f"SERVO{channel}"})
        part(f"J{10 + channel}", "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
             f"servo {channel}", "", x, HEADER_SIGNAL_Y, 0,
             {"1": f"SERVO{channel}", "2": "SERVO_V+", "3": GND})

# ---- Helpers ---------------------------------------------------------------------------------


def at(x, y):
    """Board mm (centre origin) to a KiCad position."""
    return VECTOR2I(FromMM(PAGE_X + x), FromMM(PAGE_Y + y))


def add_line(board, layer, x1, y1, x2, y2, width=0.15, parent=None):
    shape = pcbnew.PCB_SHAPE(parent or board, pcbnew.SHAPE_T_SEGMENT)
    shape.SetLayer(layer)
    shape.SetStart(at(x1, y1))
    shape.SetEnd(at(x2, y2))
    shape.SetWidth(FromMM(width))
    (parent or board).Add(shape)


def add_polyline(board, layer, points, width=0.15, parent=None, closed=True):
    pairs = list(zip(points, points[1:] + (points[:1] if closed else [])))
    for (x1, y1), (x2, y2) in pairs:
        add_line(board, layer, x1, y1, x2, y2, width, parent)


def add_text(board, text, x, y, size=1.2, layer=pcbnew.F_SilkS, angle=0, parent=None,
             thickness=None):
    item = pcbnew.PCB_TEXT(parent or board)
    item.SetText(text)
    item.SetLayer(layer)
    item.SetPosition(at(x, y))
    item.SetTextSize(VECTOR2I(FromMM(size), FromMM(size)))
    item.SetTextThickness(FromMM(thickness or size * 0.15))
    item.SetTextAngleDegrees(angle)
    (parent or board).Add(item)
    return item


# ---- Custom footprints -----------------------------------------------------------------------


def tht_pad(footprint, number, x, y, size=1.7, drill=1.0, square=False):
    pad = pcbnew.PAD(footprint)
    pad.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
    pad.SetShape(pcbnew.PAD_SHAPE_RECTANGLE if square else pcbnew.PAD_SHAPE_CIRCLE)
    pad.SetSize(VECTOR2I(FromMM(size), FromMM(size)))
    pad.SetDrillSize(VECTOR2I(FromMM(drill), FromMM(drill)))
    pad.SetLayerSet(pad.PTHMask())
    pad.SetNumber(number)
    pad.SetPosition(VECTOR2I(FromMM(x), FromMM(y)))
    footprint.Add(pad)


def fp_rect(footprint, layer, x1, y1, x2, y2, width):
    for (ax, ay), (bx_, by_) in (((x1, y1), (x2, y1)), ((x2, y1), (x2, y2)),
                                 ((x2, y2), (x1, y2)), ((x1, y2), (x1, y1))):
        shape = pcbnew.PCB_SHAPE(footprint, pcbnew.SHAPE_T_SEGMENT)
        shape.SetLayer(layer)
        shape.SetStart(VECTOR2I(FromMM(ax), FromMM(ay)))
        shape.SetEnd(VECTOR2I(FromMM(bx_), FromMM(by_)))
        shape.SetWidth(FromMM(width))
        footprint.Add(shape)


def fp_text(footprint, text, x, y, size=0.8, layer=pcbnew.F_SilkS, angle=0):
    item = pcbnew.PCB_TEXT(footprint)
    item.SetText(text)
    item.SetLayer(layer)
    item.SetPosition(VECTOR2I(FromMM(x), FromMM(y)))
    item.SetTextSize(VECTOR2I(FromMM(size), FromMM(size)))
    item.SetTextThickness(FromMM(size * 0.15))
    item.SetTextAngleDegrees(angle)
    footprint.Add(item)


def new_footprint(board, name, description):
    footprint = pcbnew.FOOTPRINT(board)
    footprint.SetFPID(pcbnew.LIB_ID("spotmicro", name))
    footprint.SetLibDescription(description)
    footprint.SetAttributes(pcbnew.FP_THROUGH_HOLE)
    footprint.Reference().SetLayer(pcbnew.F_Fab)
    footprint.Value().SetLayer(pcbnew.F_Fab)
    return footprint


def add_model(footprint, path):
    model = pcbnew.FP_3DMODEL()
    model.m_Filename = path
    footprint.Models().push_back(model)


def esp32_socket(board):
    """Two 1 x 20 female headers for the ESP32-S3 board. Origin: left row, pin 1 (GND)."""
    footprint = new_footprint(board, "ESP32-S3_WROOM_CAM_Socket",
                              "Freenove-style ESP32-S3 WROOM CAM board, 2 x 20 pins")
    for i in range(20):
        y = i * HEADER_PITCH
        tht_pad(footprint, f"L{i + 1}", 0, y, square=(i == 0))
        tht_pad(footprint, f"R{i + 1}", ESP32_ROW_SPACING, y)
        fp_text(footprint, ESP32_LEFT_PINS[i], 3.0, y, 0.8)
        fp_text(footprint, ESP32_RIGHT_PINS[i], ESP32_ROW_SPACING - 3.0, y, 0.8)
    # The board itself (approximate: USB end ~4 mm before pin 1, module end past pin 20).
    left, right = -1.6, ESP32_ROW_SPACING + 1.6
    top, bottom = -4.0, 60.0
    fp_rect(footprint, pcbnew.F_Fab, left, top, right, bottom, 0.1)
    fp_rect(footprint, pcbnew.F_CrtYd, left - 0.25, top - 0.25, right + 0.25, bottom + 0.25,
            0.05)
    fp_rect(footprint, pcbnew.F_SilkS, -1.4, -1.4, 1.4, 1.4, 0.15)  # pin 1 marker
    fp_text(footprint, "ESP32-S3", ESP32_ROW_SPACING / 2, 18.0, 1.5)
    fp_text(footprint, "USB end", ESP32_ROW_SPACING / 2, -2.5, 1.0)
    add_model(footprint, OWN_MODELS + "/esp32_s3_wroom_cam.wrl")
    return footprint


def gy87_socket(board):
    """1 x 8 female header for the GY-87; the module lies over the board behind it."""
    footprint = new_footprint(board, "GY-87_Socket", "GY-87 10DOF IMU, 1 x 8 pins")
    width, depth = GY87_SIZE
    for i, name in enumerate(GY87_PINS):
        x = i * HEADER_PITCH
        tht_pad(footprint, str(i + 1), x, 0, square=(i == 0))
        fp_text(footprint, name, x, -3.2, 0.8, angle=90)
    pins_middle = 7 * HEADER_PITCH / 2
    left, right = pins_middle - width / 2, pins_middle + width / 2
    fp_rect(footprint, pcbnew.F_Fab, left, -1.5, right, depth - 1.5, 0.1)
    fp_rect(footprint, pcbnew.F_CrtYd, left - 0.25, -1.75, right + 0.25, depth - 1.25, 0.05)
    fp_rect(footprint, pcbnew.F_SilkS, left, 1.5, right, depth - 1.5, 0.15)
    fp_text(footprint, "GY-87", pins_middle, 6.0, 1.2)
    fp_text(footprint, "X arrow to FRONT", pins_middle, 9.0, 0.8)
    add_model(footprint, OWN_MODELS + "/gy87.wrl")
    return footprint


def szbk07_mount(board):
    """The SZBK07's four M3 holes and its outline. Origin: the module's centre."""
    footprint = new_footprint(board, "SZBK07_Mount", "SZBK07 20 A buck module, M3 standoffs")
    footprint.SetAttributes(pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    hx, hy = SZBK07_HOLE_SPACING[0] / 2, SZBK07_HOLE_SPACING[1] / 2
    for i, (x, y) in enumerate(((-hx, -hy), (hx, -hy), (-hx, hy), (hx, hy))):
        pad = pcbnew.PAD(footprint)
        pad.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
        pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        pad.SetSize(VECTOR2I(FromMM(3.2), FromMM(3.2)))
        pad.SetDrillSize(VECTOR2I(FromMM(3.2), FromMM(3.2)))
        pad.SetLayerSet(pad.UnplatedHoleMask())
        pad.SetPosition(VECTOR2I(FromMM(x), FromMM(y)))
        footprint.Add(pad)
    w, h = SZBK07_SIZE[0] / 2, SZBK07_SIZE[1] / 2
    fp_rect(footprint, pcbnew.F_Fab, -w, -h, w, h, 0.1)
    fp_rect(footprint, pcbnew.F_SilkS, -w, -h, w, h, 0.15)
    fp_text(footprint, "SZBK07 on M3 standoffs", 0, 0, 1.5)
    fp_text(footprint, "fit the LiPo bracket screw first", 0, 3.0, 1.0)
    add_model(footprint, OWN_MODELS + "/szbk07.wrl")
    return footprint


CUSTOM_FOOTPRINTS = {"ESP32-S3_WROOM_CAM_Socket": esp32_socket, "GY-87_Socket": gy87_socket,
                     "SZBK07_Mount": szbk07_mount}


def load_footprint(board, footprint_id):
    library, name = footprint_id.split(":")
    if library == "spotmicro":
        return CUSTOM_FOOTPRINTS[name](board)
    footprint = pcbnew.FootprintLoad(os.path.join(KICAD_LIBS, library + ".pretty"), name)
    footprint.SetFPID(pcbnew.LIB_ID(library, name))
    # By index: a for loop over Models() gets copies, so changes would be lost.
    models = footprint.Models()
    for i in range(models.size()):
        if name in MODEL_SUBSTITUTES:
            models[i].m_Filename = MODEL_SUBSTITUTES[name]
            continue
        library_path = models[i].m_Filename.replace("${KICAD9_3DMODEL_DIR}/", "")
        if os.path.exists(os.path.join(KICAD_MODELS, library_path)):
            models[i].m_Filename = "${KIPRJMOD}/3dmodels/" + library_path
    return footprint


def save_custom_footprints():
    """Writes the custom footprints to spotmicro.pretty, for editing the board in KiCad."""
    os.makedirs(LOCAL_LIB, exist_ok=True)
    scratch = pcbnew.BOARD()
    library = pcbnew.PCB_IO_KICAD_SEXPR()
    for name, make in CUSTOM_FOOTPRINTS.items():
        library.FootprintSave(LOCAL_LIB, make(scratch))


def szbk07_holes():
    hx, hy = SZBK07_HOLE_SPACING[0] / 2, SZBK07_HOLE_SPACING[1] / 2
    cx, cy = SZBK07_CENTRE
    return [(cx + dx, cy + dy) for dx in (-hx, hx) for dy in (-hy, hy)]


# ---- 1. Placement and nets -------------------------------------------------------------------


def outline_points():
    """The plate outline, clockwise from the front-left corner."""
    half_w, half_end_w = PLATE_WIDTH / 2, PLATE_END_WIDTH / 2
    half_l, wide = PLATE_LENGTH / 2, PLATE_WIDE_HALF_LENGTH
    return [(-half_end_w, -half_l), (half_end_w, -half_l), (half_end_w, -wide),
            (half_w, -wide), (half_w, wide), (half_end_w, wide), (half_end_w, half_l),
            (-half_end_w, half_l), (-half_end_w, wide), (-half_w, wide), (-half_w, -wide),
            (-half_end_w, -wide)]


def build_board():
    board = pcbnew.NewBoard(BOARD_FILE)
    settings = board.GetDesignSettings()
    settings.SetCopperLayerCount(2)
    settings.SetBoardThickness(FromMM(1.6))
    default = settings.m_NetSettings.GetDefaultNetclass()
    default.SetClearance(FromMM(0.2))
    default.SetTrackWidth(FromMM(0.25))
    default.SetViaDiameter(FromMM(0.6))
    default.SetViaDrill(FromMM(0.3))
    settings.m_TrackMinWidth = FromMM(MIN_TRACK)
    settings.m_MinClearance = FromMM(0.2)
    settings.m_ViasMinSize = FromMM(0.6)
    settings.m_MinThroughDrill = FromMM(0.3)
    settings.m_CopperEdgeClearance = FromMM(0.4)

    nets = {}

    def net(name):
        if name not in nets:
            item = pcbnew.NETINFO_ITEM(board, name)
            board.Add(item)
            nets[name] = item
        return nets[name]

    for p in PARTS:
        footprint = load_footprint(board, p["footprint"])
        footprint.SetReference(p["ref"])
        footprint.SetValue(p["value"])
        footprint.Value().SetLayer(pcbnew.F_Fab)
        if p["lcsc"]:
            footprint.SetField("LCSC", p["lcsc"])
            field = footprint.GetFieldByName("LCSC")
            field.SetLayer(pcbnew.F_Fab)
            field.SetVisible(False)
            # Small parts keep their reference off the silkscreen (it would cover the pads).
            footprint.Reference().SetLayer(pcbnew.F_Fab)
        else:
            footprint.SetAttributes(footprint.GetAttributes() | pcbnew.FP_THROUGH_HOLE)
        board.Add(footprint)
        footprint.SetPosition(at(p["x"], p["y"]))
        footprint.SetOrientationDegrees(p["rotation"])
        for pad in footprint.Pads():
            if pad.GetNumber() in p["nets"]:
                pad.SetNet(net(p["nets"][pad.GetNumber()]))
            # Header ground pins between signal tracks: solid to the ground copper, as thermal
            # spokes may not all fit.
            if p["ref"] == "J8" and pad.GetNumber() == "1":
                pad.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
        # Servo headers sit 2.54 mm apart, so their own outlines would overlap: each leg
        # group gets one outline instead (add_labels). The wire pads are labelled there too.
        if p["value"].startswith("servo") or p["footprint"].startswith("Connector_Wire"):
            footprint.Reference().SetLayer(pcbnew.F_Fab)
            for item in list(footprint.GraphicalItems()):
                if item.GetLayer() == pcbnew.F_SilkS and item.GetClass() != "PCB_FIELD":
                    footprint.Remove(item)

    mount = szbk07_mount(board)
    mount.SetReference("M1")
    mount.SetValue("SZBK07")
    board.Add(mount)
    mount.SetPosition(at(*SZBK07_CENTRE))

    for i, (x, y) in enumerate(BRACKET_HOLES):
        hole = load_footprint(board, "MountingHole:MountingHole_3.2mm_M3")
        hole.SetReference(f"H{i + 1}")
        hole.SetAttributes(hole.GetAttributes() | pcbnew.FP_EXCLUDE_FROM_BOM)
        board.Add(hole)
        hole.SetPosition(at(x, y))

    add_polyline(board, pcbnew.Edge_Cuts, outline_points(), 0.1)
    return board, net


# ---- 2. Power copper -------------------------------------------------------------------------


def add_zone(board, net, layer, points, priority, connection=pcbnew.ZONE_CONNECTION_FULL,
             min_width=0.25):
    zone = pcbnew.ZONE(board)
    zone.SetLayer(layer)
    zone.SetNet(net)
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in points:
        point = at(x, y)
        outline.Append(point.x, point.y)
    zone.SetAssignedPriority(priority)
    zone.SetPadConnection(connection)
    zone.SetMinThickness(FromMM(min_width))
    zone.SetThermalReliefGap(FromMM(0.3))
    zone.SetThermalReliefSpokeWidth(FromMM(0.5))
    zone.SetLocalClearance(FromMM(0.3))
    zone.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    board.Add(zone)
    return zone


def keepout(board, layer, points, copper=False):
    """A rule area: no tracks or vias in it (and no zone copper either, with copper=True)."""
    area = pcbnew.ZONE(board)
    area.SetIsRuleArea(True)
    area.SetDoNotAllowTracks(True)
    area.SetDoNotAllowVias(True)
    area.SetDoNotAllowPads(False)
    area.SetDoNotAllowCopperPour(copper)
    area.SetDoNotAllowFootprints(False)
    area.SetLayer(layer)
    outline = area.Outline()
    outline.NewOutline()
    for x, y in points:
        point = at(x, y)
        outline.Append(point.x, point.y)
    board.Add(area)


def rect(x1, y1, x2, y2):
    return [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]


def add_track(board, net, points, width=0.3, layer=pcbnew.F_Cu):
    for (x1, y1), (x2, y2) in zip(points, points[1:]):
        track = pcbnew.PCB_TRACK(board)
        track.SetStart(at(x1, y1))
        track.SetEnd(at(x2, y2))
        track.SetWidth(FromMM(width))
        track.SetLayer(layer)
        track.SetNet(net)
        board.Add(track)


def add_via(board, net, x, y, size=0.6, drill=0.3):
    via = pcbnew.PCB_VIA(board)
    via.SetPosition(at(x, y))
    via.SetWidth(FromMM(size))
    via.SetDrill(FromMM(drill))
    via.SetNet(net)
    board.Add(via)


def pad_xy(board, ref, number):
    """Board mm position of a pad (the first with that number)."""
    pad = next(p for p in board.FindFootprintByReference(ref).Pads() if p.GetNumber() == number)
    position = pad.GetPosition()
    return ToMM(position.x) - PAGE_X, ToMM(position.y) - PAGE_Y


# Nets carried by zones and the tracks drawn here, not by the autorouter.
PREROUTED_NETS = {GND, "VBAT", "VBAT_FUSED", "VSW", "SW", "+5V3", "SERVO_V+", "FB", "SS",
                  "LED_5V", "LED_SERVO"}
# The buck converter's chip and its feedback and soft-start parts: the autorouter keeps out.
BUCK_KEEPOUT = (bx - 2.3, by - 2.2, bx + 3.4, by + 4.6)


def add_power_copper(board, net):
    half_w = PLATE_WIDTH / 2
    edge = half_w - SLOT_DEPTH + 1.0  # copper may run under the slot, just not to the edge

    # Battery: XT60 + -> fuse, fuse -> switch pad.
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        add_zone(board, net("VBAT"), layer, rect(-1.0, -66.0, 16.5, -49.5), 10)
        add_zone(board, net("VBAT_FUSED"), layer, rect(19.0, -59.0, 44.0, -50.0), 10)
    # Switched battery: switch pad -> SZBK07 input, and the buck's input on the top layer.
    vsw_top = [(bx + 1.6, -49.0), (44.0, -49.0), (44.0, -28.5), (34.0, -28.5), (34.0, by + 0.4),
               (bx + 1.6, by + 0.4)]
    add_zone(board, net("VSW"), pcbnew.F_Cu, vsw_top, 10)
    add_zone(board, net("VSW"), pcbnew.B_Cu,
             [(26.0, -49.0), (44.0, -49.0), (44.0, -28.5), (34.0, -28.5), (34.0, -42.5),
              (26.0, -42.5)], 10)

    # Buck output: inductor, output capacitors, feedback top resistor, diode, LED.
    add_zone(board, net("+5V3"), pcbnew.F_Cu,
             [(bx - 11.0, by - 6.6), (bx - 2.3, by - 6.6), (bx - 2.3, by + 1.9),
              (bx - 3.15, by + 1.9), (bx - 3.15, by + 3.5), (bx - 11.0, by + 3.5)], 15,
             min_width=0.2)

    # Servo rail: SZBK07 out -> capacitors -> the headers' middle row, on top; and the
    # header row again on the bottom for more copper.
    rail_left = header_x(0) - 1.6
    rail_y1, rail_y2 = HEADER_SIGNAL_Y + 1.0, HEADER_SIGNAL_Y + 2 * HEADER_PITCH - 1.0
    feed = [(26.0, 34.0), (edge - 1.0, 34.0), (edge - 1.0, rail_y2), (rail_left, rail_y2),
            (rail_left, rail_y1), (26.0, rail_y1)]
    add_zone(board, net("SERVO_V+"), pcbnew.F_Cu, feed, 10)
    add_zone(board, net("SERVO_V+"), pcbnew.B_Cu, rect(rail_left, rail_y1, 26.0, rail_y2), 10)
    # Vias joining the two layers' rails, in the gaps between the header groups.
    for slot in (3, 7, 11, 15):
        add_via(board, net("SERVO_V+"), (slot - 9.5) * HEADER_PITCH,
                HEADER_SIGNAL_Y + HEADER_PITCH, 0.8, 0.4)

    # No copper under screw heads and standoffs (a head over two nets would short them), nor
    # right round the parts' plastic pegs.
    holes = [(x, y, SCREW_KEEPOUT_RADIUS) for x, y in BRACKET_HOLES + szbk07_holes()]
    for footprint in board.GetFootprints():
        if footprint.GetReference().startswith(("H", "M")):
            continue
        for pad in footprint.Pads():
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                position = pad.GetPosition()
                holes.append((ToMM(position.x) - PAGE_X, ToMM(position.y) - PAGE_Y,
                              ToMM(pad.GetDrillSize().x) / 2 + 0.4))
    for x, y, radius in holes:
        circle = [(x + radius * math.cos(a * math.pi / 12), y + radius * math.sin(a * math.pi / 12))
                  for a in range(24)]
        for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
            keepout(board, layer, circle, copper=True)

    # Ground everywhere else, both layers.
    full = outline_points()
    add_zone(board, net(GND), pcbnew.F_Cu, full, 0, pcbnew.ZONE_CONNECTION_THT_THERMAL)
    add_zone(board, net(GND), pcbnew.B_Cu, full, 0, pcbnew.ZONE_CONNECTION_THT_THERMAL)

    # Buck tracks, from the chip's pads to its parts.
    def pin(number):
        return pad_xy(board, "U2", number)

    # Switch node: pins 1-3 joined at their outer ends, then a wide track to the inductor.
    sw_bar_x = bx - 1.75
    add_track(board, net("SW"), [(sw_bar_x, pin("1")[1]), (sw_bar_x, pin("3")[1])], 0.25)
    l1_sw = pad_xy(board, "L1", "2")
    add_track(board, net("SW"), [(sw_bar_x, by - 0.25), (bx - 2.4, by - 0.25)], 0.4)
    add_track(board, net("SW"), [(bx - 2.4, by - 0.25), (l1_sw[0], by - 0.25)], 0.8)
    # Input: pins 10-12 joined at their outer ends, to the first input capacitor and EN.
    vin_bar_x = bx + 1.75
    add_track(board, net("VSW"), [(vin_bar_x, pin("12")[1]), (vin_bar_x, pin("10")[1])], 0.25)
    add_track(board, net("VSW"), [(vin_bar_x, pin("12")[1]), pad_xy(board, "C1", "2")], 0.4)
    add_track(board, net("VSW"), [pin("13"), (pin("13")[0], by - 2.1), (bx + 1.9, by - 2.1)], 0.25)
    # Output sense: VOS straight up, over the output capacitor's ground pad, to its + pad.
    c6_out = pad_xy(board, "C6", "1")
    add_track(board, net("+5V3"), [pin("14"), (pin("14")[0], by - 6.0), (c6_out[0], by - 6.0),
                                   c6_out], 0.25)
    # Ground pins 6, 7 and 15 to the exposed pad (8 and 16 sit at the corners, too close to
    # pins 9 and 1; the ground copper reaches them from outside).
    for number in ("6", "7"):
        x, y = pin(number)
        add_track(board, net(GND), [(x, y), (x, by + 0.6)], 0.25)
    x, y = pin("15")
    add_track(board, net(GND), [(x, y), (x, by - 0.6)], 0.25)
    add_via(board, net(GND), bx, by)
    # Feedback: pin 5 down to the divider.
    r2_fb, r1_fb = pad_xy(board, "R2", "1"), pad_xy(board, "R1", "2")
    add_track(board, net("FB"), [pin("5"), r2_fb], 0.25)
    add_track(board, net("FB"), [r1_fb, r2_fb], 0.25)
    # Soft start: pin 9 right, then down to its capacitor.
    c4_ss = pad_xy(board, "C4", "1")
    add_track(board, net("SS"), [pin("9"), (c4_ss[0], pin("9")[1]), c4_ss], 0.25)
    # The two power LEDs sit in other nets' copper, so their short links are drawn here too.
    add_track(board, net("LED_5V"), [pad_xy(board, "R3", "2"), pad_xy(board, "D2", "2")], 0.25)
    add_track(board, net("LED_SERVO"), [pad_xy(board, "R4", "2"), pad_xy(board, "D3", "2")],
              0.25)

    # Ground vias beside the small parts' ground pads (most sit in other nets' copper).
    for ref, number, dx, dy in (("C1", "1", 1.0, 0), ("C2", "1", 1.0, 0), ("C3", "2", 0, -1.1),
                                ("C4", "2", 0, 1.1), ("C5", "2", 0, -1.4), ("C6", "2", 1.0, 0),
                                ("R2", "2", 0, 1.1), ("C7", "2", 0, 1.3), ("D2", "1", -1.1, 0),
                                ("R11", "2", 0, 1.1), ("C10", "2", 0, 1.1), ("C8", "2", 0, -1.2),
                                ("C9", "2", 0, -1.3), ("C13", "2", 0, -1.1), ("D3", "1", 0, 1.1)):
        x, y = pad_xy(board, ref, number)
        add_via(board, net(GND), x + dx, y + dy)

    # PCA9685 ground pins (address pins A0-A5, EXTCLK, VSS): joined at their outer ends and
    # taken to the bottom ground through a via, as the servo tracks fence them in on top.
    for pins, side in ((("1", "2", "3", "4", "5"), -1), (("24", "25"), 1), (("14",), -1)):
        ends = [pad_xy(board, "U1", number) for number in pins]
        bar_x = ends[0][0] + side * 0.45
        add_track(board, net(GND), [(bar_x, ends[0][1]), (bar_x, ends[-1][1])], 0.25)
        middle_y = sum(y for _, y in ends) / len(ends)
        via_x = ends[0][0] + side * 1.6
        add_track(board, net(GND), [(bar_x, middle_y), (via_x, middle_y)], 0.25)
        add_via(board, net(GND), via_x, middle_y)


# ---- Labels ----------------------------------------------------------------------------------


def add_labels(board):
    add_text(board, "SpotMicro main board v1", -28.0, -55.0, 1.5)
    add_text(board, "FRONT ^", -28.0, -72.0, 1.5)
    add_text(board, "- BATTERY +", -1.4, -53.0, 1.0)
    add_text(board, "FUSE 15A", 22.0, -48.8, 1.0)
    add_text(board, "SWITCH", 38.0, -49.5, 1.0)
    add_text(board, "IN+", 39.0, -28.0, 1.0)
    add_text(board, "IN-", 29.0, -28.0, 1.0)
    add_text(board, "OUT-", 30.0, 34.5, 1.0)
    add_text(board, "OUT+", 38.0, 34.5, 1.0)
    add_text(board, "5V", BUCK[0] - 14.0, BUCK[1] - 6.0, 0.8)
    add_text(board, "SERVO", 42.0, 57.3, 0.8)
    add_text(board, "OLED", -44.0, 38.5, 0.8)
    add_text(board, "SIG", header_x(0) - 3.5, HEADER_SIGNAL_Y, 0.8)
    add_text(board, "6V", header_x(0) - 3.5, HEADER_SIGNAL_Y + HEADER_PITCH, 0.8)
    add_text(board, "GND", header_x(0) - 3.5, HEADER_SIGNAL_Y + 2 * HEADER_PITCH, 0.8)
    label_y = HEADER_SIGNAL_Y + 2 * HEADER_PITCH + 2.4
    for name, channels in SERVO_GROUPS:
        left = header_x(channels[0]) - HEADER_PITCH / 2
        right = header_x(channels[-1]) + HEADER_PITCH / 2
        add_polyline(board, pcbnew.F_SilkS,
                     rect(left, HEADER_SIGNAL_Y - 1.4, right, HEADER_SIGNAL_Y + 2 * HEADER_PITCH + 1.4))
        for i, channel in enumerate(channels):
            text = JOINT_NAMES[i][0].upper() if name != "SPARE" else str(channel)
            add_text(board, text, header_x(channel), label_y, 0.9)
        middle = sum(header_x(c) for c in channels) / len(channels)
        add_text(board, name, middle, label_y + 2.0, 1.1)
    add_text(board, "H F K = hip femur knee, channels 0-11 in robot_config.h order",
             0, label_y + 4.4, 0.8)


# ---- 3. Routing ------------------------------------------------------------------------------


def route(board):
    """Routes the remaining nets with Freerouting.

    Freerouting is given a copy of the board in which the prerouted nets' pads have no net
    (it sees them as plain obstacles) and their copper is replaced by keep-out areas.
    """
    jar = os.environ.get("FREEROUTING_JAR")
    if not jar:
        sys.exit("set FREEROUTING_JAR to freerouting-2.5.0.jar")
    work = os.path.join(HERE, "routing")
    os.makedirs(work, exist_ok=True)
    copy_file = os.path.join(work, "for_routing.kicad_pcb")
    pcbnew.SaveBoard(copy_file, board)
    copy = pcbnew.LoadBoard(copy_file)
    # Freerouting still narrows a few tracks to 0.187 mm where they leave fine-pitch pins,
    # and they are widened to MIN_TRACK afterwards: 0.01 mm of extra clearance here leaves
    # room for that.
    copy.GetDesignSettings().m_NetSettings.GetDefaultNetclass().SetClearance(FromMM(0.21))
    for zone in list(copy.Zones()):
        if zone.GetIsRuleArea():
            continue
        if zone.GetNetname() != GND:
            outline = zone.Outline().Outline(0)
            points = [(ToMM(outline.CPoint(i).x) - PAGE_X, ToMM(outline.CPoint(i).y) - PAGE_Y)
                      for i in range(outline.PointCount())]
            keepout(copy, zone.GetLayer(), points)
        copy.Remove(zone)
    keepout(copy, pcbnew.F_Cu, rect(*BUCK_KEEPOUT))
    # The prerouted tracks and vias become keep-outs of their own size.
    for track in list(copy.GetTracks()):
        if track.GetNetname() not in PREROUTED_NETS:
            continue
        half = ToMM(track.GetWidth()) / 2
        if track.GetClass() == "PCB_VIA":
            x, y = (ToMM(track.GetPosition().x) - PAGE_X, ToMM(track.GetPosition().y) - PAGE_Y)
            for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
                keepout(copy, layer, rect(x - half, y - half, x + half, y + half))
        else:
            (x1, y1), (x2, y2) = [(ToMM(p.x) - PAGE_X, ToMM(p.y) - PAGE_Y)
                                  for p in (track.GetStart(), track.GetEnd())]
            keepout(copy, track.GetLayer(), rect(min(x1, x2) - half, min(y1, y2) - half,
                                                 max(x1, x2) + half, max(y1, y2) + half))
        copy.Remove(track)
    for footprint in copy.GetFootprints():
        for pad in footprint.Pads():
            if pad.GetNetname() in PREROUTED_NETS:
                pad.SetNetCode(0)
    dsn, ses = os.path.join(work, "board.dsn"), os.path.join(work, "board.ses")
    if not pcbnew.ExportSpecctraDSN(copy, dsn):
        sys.exit("Specctra export failed")
    # Automatic neck-down squeezes tracks to 0.125 mm between pins, too thin to widen.
    subprocess.run(["java", "-jar", jar, "-de", dsn, "-do", ses, "-mp", "100", "-mt", "4",
                    "--router.automatic_neckdown=false"], check=True)
    for track in list(copy.GetTracks()):
        copy.Remove(track)
    if not pcbnew.ImportSpecctraSES(copy, ses):
        sys.exit("Specctra import failed")
    for track in copy.GetTracks():
        clone = track.Duplicate()
        clone.SetNet(board.FindNet(track.GetNetname()))
        # Freerouting narrows tracks where they leave fine-pitch pins; JLCPCB's minimum for
        # 2 oz copper is 0.2 mm.
        if clone.GetClass() != "PCB_VIA" and clone.GetWidth() < FromMM(MIN_TRACK):
            clone.SetWidth(FromMM(MIN_TRACK))
        board.Add(clone)
    remove_dangling_tracks(board)


def remove_dangling_tracks(board):
    """Removes autorouter leftovers: track pieces with an end that touches nothing."""
    def touches(point, item, net):
        for other in board.GetTracks():
            # By ID: pcbnew gives a new Python wrapper each time, so "is" never matches.
            if other.m_Uuid == item.m_Uuid or other.GetNetCode() != net:
                continue
            if other.GetClass() == "PCB_VIA":
                if (other.GetPosition() - point).EuclideanNorm() <= other.GetWidth(pcbnew.F_Cu) / 2:
                    return True
            elif other.GetLayer() == item.GetLayer() and point in (other.GetStart(), other.GetEnd()):
                return True
        for footprint in board.GetFootprints():
            for pad in footprint.Pads():
                if pad.GetNetCode() == net and pad.IsOnLayer(item.GetLayer()) and \
                        pad.HitTest(point):
                    return True
        return False

    removed = True
    while removed:
        removed = False
        for track in list(board.GetTracks()):
            if track.GetClass() == "PCB_VIA" or track.GetNetname() in PREROUTED_NETS:
                continue
            net = track.GetNetCode()
            if not (touches(track.GetStart(), track, net) and touches(track.GetEnd(), track, net)):
                board.Delete(track)
                removed = True


# ---- 4. Fill, save, fabrication files --------------------------------------------------------


def write_fab_files(board):
    os.makedirs(FAB_DIR, exist_ok=True)
    gerber_dir = os.path.join(FAB_DIR, "gerbers")
    subprocess.run(["kicad-cli", "pcb", "export", "gerbers", "--output", gerber_dir + "/",
                    "--layers", "F.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,"
                    "Edge.Cuts", "--subtract-soldermask", BOARD_FILE], check=True)
    subprocess.run(["kicad-cli", "pcb", "export", "drill", "--output", gerber_dir + "/",
                    "--format", "excellon", "--excellon-separate-th", BOARD_FILE], check=True)
    shutil.make_archive(os.path.join(FAB_DIR, "gerbers_jlcpcb"), "zip", gerber_dir)

    # JLCPCB assembly: BOM grouped by value and part, placement (CPL) per part.
    smd = [p for p in PARTS if p["lcsc"]]
    groups = {}
    for p in smd:
        key = (p["value"], p["footprint"].split(":")[1], p["lcsc"])
        groups.setdefault(key, []).append(p["ref"])
    with open(os.path.join(FAB_DIR, "bom_jlcpcb.csv"), "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (value, footprint, lcsc), refs in sorted(groups.items()):
            writer.writerow([value, ",".join(refs), footprint, lcsc])
    # Placement from KiCad's position export, so it shares the gerbers' coordinates.
    positions = os.path.join(FAB_DIR, "positions.csv")
    subprocess.run(["kicad-cli", "pcb", "export", "pos", "--format", "csv", "--units", "mm",
                    "--side", "front", "--output", positions, BOARD_FILE], check=True)
    assembled = {p["ref"] for p in smd}
    with open(positions) as f, open(os.path.join(FAB_DIR, "cpl_jlcpcb.csv"), "w",
                                    newline="") as out:
        writer = csv.writer(out)
        writer.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for row in csv.DictReader(f):
            if row["Ref"] in assembled:
                writer.writerow([row["Ref"], row["PosX"] + "mm", row["PosY"] + "mm", "Top",
                                 row["Rot"]])
    os.remove(positions)
    # Hand-soldered parts, for ordering separately.
    with open(os.path.join(FAB_DIR, "hand_soldered.csv"), "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["Reference", "Value", "What to buy"])
        for p in PARTS:
            if not p["lcsc"]:
                kind = p["footprint"].split(":")[1]
                writer.writerow([p["ref"], p["value"], HAND_SOLDERED.get(p["ref"]) or
                                 HAND_SOLDERED.get(kind, kind)])


# What each hand-soldered footprint is, in shop terms.
HAND_SOLDERED = {
    "U3": "2 x female header 1x20, 2.54 mm",
    "U4": "female header 1x8, 2.54 mm",
    "J1": "XT60PW-M (right-angle PCB male), LCSC C98732",
    "F1": "Littelfuse 178.6165.0002 ATO fuse holder + 15 A blade fuse",
    "SolderWire-2sqmm_1x01_D2mm_OD3.9mm": "solder pad: 14 AWG silicone wire",
    "CP_Radial_D10.0mm_P5.00mm": "1000 uF 10 V (or 16 V) electrolytic, 10 mm, 5 mm pitch",
    "PinHeader_1x04_P2.54mm_Vertical": "male header 1x4, 2.54 mm",
    "PinHeader_1x03_P2.54mm_Vertical": "male header 1x3, 2.54 mm (or one 3 x 20 strip)",
}


def write_library_table():
    """Lets KiCad find the custom footprints when the board is opened in the editor."""
    with open(os.path.join(HERE, "fp-lib-table"), "w") as f:
        f.write('(fp_lib_table\n  (version 7)\n'
                '  (lib (name "spotmicro")(type "KiCad")(uri "${KIPRJMOD}/spotmicro.pretty")'
                '(options "")(descr "SpotMicro main board parts"))\n)\n')


# Freerouting gives a different result on each run, and now and then one with a problem
# (such as a ground island cut off by a track), so each result is checked with KiCad's DRC
# and routed again if needed. These DRC findings are intended (see README.md).
ROUTING_ATTEMPTS = 5
ACCEPTED_DRC = {"courtyards_overlap", "silk_edge_clearance", "lib_footprint_issues",
                "lib_footprint_mismatch"}


def drc_problems():
    """KiCad's DRC findings on the saved board, other than the accepted ones."""
    report = os.path.join(HERE, "routing", "drc.json")
    subprocess.run(["kicad-cli", "pcb", "drc", "--format", "json", "--all-track-errors",
                    "-o", report, BOARD_FILE], check=True, capture_output=True)
    with open(report) as f:
        result = json.load(f)
    findings = result["violations"] + result["unconnected_items"]
    return [v["description"] for v in findings if v["type"] not in ACCEPTED_DRC]


def main():
    save_custom_footprints()
    write_library_table()
    routing = "--no-route" not in sys.argv
    for attempt in range(1, ROUTING_ATTEMPTS + 1):
        board, net = build_board()
        add_power_copper(board, net)
        add_labels(board)
        if routing:
            route(board)
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
        pcbnew.SaveBoard(BOARD_FILE, board)
        if not routing:
            break
        problems = drc_problems()
        if not problems:
            break
        print(f"routing attempt {attempt}: DRC found", problems)
    else:
        sys.exit(f"no clean routing in {ROUTING_ATTEMPTS} attempts")
    if routing:
        write_fab_files(board)
    print("saved", BOARD_FILE)


if __name__ == "__main__":
    main()
