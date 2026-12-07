"""Simple 3D models (VRML) for the parts KiCad has no model for, so the 3D view and the
renders show the whole board: the ESP32-S3 camera board and the GY-87 in their sockets, the
SZBK07 on its standoffs, the XT60PW-M and the ATO fuse holder with its fuse.

They are made of boxes and cylinders, with sizes from the photos in esp32_pic/ and the
footprints; good enough to see what sits where and how tall it is, not for mechanical fit.

Run with python3; it writes spotmicro.3dshapes/*.wrl, which make_board.py points the
footprints at.
"""

import math
import os

from make_board import (ESP32_ROW_SPACING, GY87_PINS, GY87_SIZE, HEADER_PITCH,
                        SZBK07_HOLE_SPACING, SZBK07_SIZE)

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.join(HERE, "spotmicro.3dshapes")

# KiCad reads VRML in units of 0.1 inch.
MM = 1 / 2.54

BLACK = (0.08, 0.08, 0.08)
DARK_GREY = (0.25, 0.25, 0.27)
SILVER = (0.75, 0.75, 0.75)
GOLD = (0.85, 0.7, 0.3)
BRASS = (0.8, 0.65, 0.3)
BOARD_BLACK = (0.05, 0.05, 0.06)
BOARD_BLUE = (0.1, 0.25, 0.65)
TERMINAL_BLUE = (0.15, 0.4, 0.8)
TRIMPOT_BLUE = (0.2, 0.35, 0.85)
XT60_YELLOW = (0.95, 0.75, 0.1)
FUSE_BLUE = (0.2, 0.45, 0.9)
ALUMINIUM = (0.8, 0.82, 0.85)

# Heights (mm above the main board).
SOCKET_HEIGHT = 8.5  # 2.54 mm female header
SPACER_HEIGHT = 2.5  # the plastic strip of the module's male header
MODULE_BOARD_Z = SOCKET_HEIGHT + SPACER_HEIGHT
MODULE_BOARD_THICKNESS = 1.6


def outward(points, face):
    """The face's corners in the order VRML wants: counter-clockwise seen from outside, so
    the face's normal (right-hand rule, Newell's method) points away from the solid's centre.
    Works because every solid here is convex."""
    nx = ny = nz = 0.0
    for a, b in zip(face, face[1:] + face[:1]):
        (x1, y1, z1), (x2, y2, z2) = points[a], points[b]
        nx += (y1 - y2) * (z1 + z2)
        ny += (z1 - z2) * (x1 + x2)
        nz += (x1 - x2) * (y1 + y2)
    centre = [sum(p[i] for p in points) / len(points) for i in range(3)]
    face_centre = [sum(points[i][k] for i in face) / len(face) for k in range(3)]
    away = [face_centre[k] - centre[k] for k in range(3)]
    if nx * away[0] + ny * away[1] + nz * away[2] < 0:
        return face[::-1]
    return face


class Model:
    """Collects shapes in footprint coordinates: mm, x right, y down (as in the PCB editor),
    z up from the board."""

    def __init__(self):
        self.shapes = []

    def solid(self, points, faces, color):
        """Adds a solid from its corners (x, y, z) and faces (lists of corner indexes)."""
        self.shapes.append((points, faces, color))

    def box(self, x1, y1, x2, y2, z1, z2, color):
        points = [(x, y, z) for z in (z1, z2) for y in (y1, y2) for x in (x1, x2)]
        faces = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2],
                 [1, 3, 7, 5]]
        self.solid(points, faces, color)

    def cylinder(self, cx, cy, radius, z1, z2, color, sides=24):
        """Upright cylinder (or, with few sides, a prism: 6 sides makes a hex standoff)."""
        ring = [(cx + radius * math.cos(2 * math.pi * i / sides),
                 cy + radius * math.sin(2 * math.pi * i / sides)) for i in range(sides)]
        points = [(x, y, z1) for x, y in ring] + [(x, y, z2) for x, y in ring]
        faces = [list(range(sides))[::-1], list(range(sides, 2 * sides))]
        faces += [[i, (i + 1) % sides, sides + (i + 1) % sides, sides + i]
                  for i in range(sides)]
        self.solid(points, faces, color)

    def female_header(self, x, y, pins, along_x):
        """A 1 x n female header on the board, its first pin at (x, y)."""
        half = HEADER_PITCH / 2
        length = pins * HEADER_PITCH
        if along_x:
            self.box(x - half, y - half, x - half + length, y + half, 0, SOCKET_HEIGHT, BLACK)
        else:
            self.box(x - half, y - half, x + half, y - half + length, 0, SOCKET_HEIGHT, BLACK)

    def male_header(self, x, y, pins, along_x, board_top):
        """The module's male header: plastic strip under the module board, pin tips above."""
        half = HEADER_PITCH / 2
        length = pins * HEADER_PITCH
        x2, y2 = (x - half + length, y + half) if along_x else (x + half, y - half + length)
        self.box(x - half, y - half, x2, y2, SOCKET_HEIGHT, MODULE_BOARD_Z, BLACK)
        for i in range(pins):
            px, py = (x + i * HEADER_PITCH, y) if along_x else (x, y + i * HEADER_PITCH)
            self.box(px - 0.32, py - 0.32, px + 0.32, py + 0.32, board_top, board_top + 2.0,
                     GOLD)

    def save(self, name):
        """Writes the model as VRML 2, flipping y (VRML y is up the page)."""
        lines = ["#VRML V2.0 utf8", "# SpotMicro main board: drawn by make_models.py"]
        for points, faces, color in self.shapes:
            points = [(x, -y, z) for x, y, z in points]
            coords = ", ".join(f"{x * MM:.4f} {y * MM:.4f} {z * MM:.4f}" for x, y, z in points)
            faces = [outward(points, face) for face in faces]
            indexes = ", ".join(" ".join(str(i) for i in face) + " -1" for face in faces)
            r, g, b = color
            lines.append(
                "Shape {\n"
                "  appearance Appearance { material Material {\n"
                f"    diffuseColor {r} {g} {b} specularColor 0.3 0.3 0.3 shininess 0.4 }} }}\n"
                "  geometry IndexedFaceSet {\n"
                "    solid TRUE\n"
                f"    coord Coordinate {{ point [ {coords} ] }}\n"
                f"    coordIndex [ {indexes} ]\n"
                "  }\n"
                "}")
        os.makedirs(MODEL_DIR, exist_ok=True)
        with open(os.path.join(MODEL_DIR, name), "w") as f:
            f.write("\n".join(lines) + "\n")


def esp32_board():
    """The ESP32-S3 WROOM CAM board in its two 1 x 20 sockets. Origin: left row, pin 1;
    the USB end is at -y (the board's front)."""
    model = Model()
    right = ESP32_ROW_SPACING
    for x in (0, right):
        model.female_header(x, 0, 20, along_x=False)
        model.male_header(x, 0, 20, along_x=False,
                          board_top=MODULE_BOARD_Z + MODULE_BOARD_THICKNESS)
    bottom = MODULE_BOARD_Z
    top = bottom + MODULE_BOARD_THICKNESS
    model.box(-1.6, -4.0, right + 1.6, 55.0, bottom, top, BOARD_BLACK)
    # Two USB-C ports at the front end, sticking out a little past the board.
    for x in (6.5, right - 6.5):
        model.box(x - 4.5, -5.0, x + 4.5, 2.5, top, top + 3.2, SILVER)
    # Boot and reset buttons.
    for x in (3.5, right - 3.5):
        model.box(x - 1.5, 5.0, x + 1.5, 8.0, top, top + 1.5, SILVER)
        model.cylinder(x, 6.5, 0.8, top + 1.5, top + 2.0, BLACK, sides=12)
    # Camera connector (FPC).
    model.box(4.0, 10.0, right - 4.0, 14.0, top, top + 2.0, DARK_GREY)
    # ESP32-S3-WROOM-1 module at the rear end: metal shield, then the antenna, which runs
    # past the end of the board.
    module_left, module_right = right / 2 - 9.0, right / 2 + 9.0
    model.box(module_left, 35.5, module_right, 61.0, top, top + 0.8, BOARD_BLACK)
    model.box(module_left + 0.6, 36.0, module_right - 0.6, 53.0, top + 0.8, top + 3.1,
              SILVER)
    # The OV2640 camera, on its flex cable, stuck to the top of the module.
    model.box(right / 2 - 4.25, 26.0, right / 2 + 4.25, 34.5, top + 3.1, top + 7.5, BLACK)
    model.cylinder(right / 2, 30.25, 3.0, top + 7.5, top + 9.5, BLACK)
    model.cylinder(right / 2, 30.25, 1.5, top + 9.5, top + 9.6, (0.5, 0.1, 0.3))
    model.box(right / 2 - 3.0, 14.0, right / 2 + 3.0, 26.0, top + 2.0, top + 2.2,
              (0.85, 0.55, 0.15))
    model.save("esp32_s3_wroom_cam.wrl")


def gy87():
    """The GY-87 lying flat over the board, held by its 1 x 8 header. Origin: pin 1."""
    model = Model()
    pins = len(GY87_PINS)
    model.female_header(0, 0, pins, along_x=True)
    width, depth = GY87_SIZE
    middle = (pins - 1) * HEADER_PITCH / 2
    bottom = MODULE_BOARD_Z
    top = bottom + MODULE_BOARD_THICKNESS
    model.male_header(0, 0, pins, along_x=True, board_top=top)
    model.box(middle - width / 2, -1.5, middle + width / 2, depth - 1.5, bottom, top,
              BOARD_BLUE)
    model.box(middle - 2.0, 4.0, middle + 2.0, 8.0, top, top + 0.9, BLACK)  # MPU6050
    model.box(middle + 4.5, 4.5, middle + 7.5, 7.5, top, top + 0.9, BLACK)  # HMC5883L
    model.box(middle - 7.5, 4.5, middle - 3.9, 8.3, top, top + 0.9, SILVER)  # BMP180
    model.box(middle - 8.5, 10.5, middle - 5.0, 13.5, top, top + 1.6, BLACK)  # regulator
    model.save("gy87.wrl")


def szbk07():
    """The SZBK07 20 A buck module on four 10 mm standoffs. Origin: the module's centre;
    input terminals at the front (-y), output at the rear."""
    model = Model()
    standoff = 10.0
    hx, hy = SZBK07_HOLE_SPACING[0] / 2, SZBK07_HOLE_SPACING[1] / 2
    for x in (-hx, hx):
        for y in (-hy, hy):
            model.cylinder(x, y, 2.75, 0, standoff, BRASS, sides=6)
            model.cylinder(x, y, 2.75, standoff + 1.6, standoff + 3.6, SILVER, sides=6)
    w, h = SZBK07_SIZE[0] / 2, SZBK07_SIZE[1] / 2
    bottom, top = standoff, standoff + 1.6
    model.box(-w, -h, w, h, bottom, top, BOARD_BLUE)
    # Aluminium heatsink across the middle, with fins.
    model.box(-18.0, -6.0, 18.0, 6.0, top, top + 4.0, ALUMINIUM)
    for i in range(8):
        y = -5.6 + i * 1.6
        model.box(-18.0, y, 18.0, y + 0.8, top + 4.0, top + 20.0, ALUMINIUM)
    # Big inductor and two electrolytic capacitors, either side of the heatsink.
    model.box(-21.0, 8.0, -3.0, 24.0, top, top + 11.0, DARK_GREY)
    for x in (4.0, 14.5):
        model.cylinder(x, 16.0, 5.0, top, top + 17.0, BLACK)
        model.cylinder(x, 16.0, 4.2, top + 17.0, top + 17.2, SILVER)
    model.cylinder(-12.0, -17.0, 5.0, top, top + 17.0, BLACK)
    model.cylinder(-12.0, -17.0, 4.2, top + 17.0, top + 17.2, SILVER)
    # Voltage and current trimpots.
    for x in (-1.0, 4.0, 9.0):
        model.box(x - 2.4, -14.0, x + 2.4, -9.0, top, top + 5.0, TRIMPOT_BLUE)
        model.cylinder(x, -11.5, 1.0, top + 5.0, top + 5.6, GOLD, sides=12)
    # Screw terminals: input at the front end, output at the rear.
    for y in (-h + 1.0, h - 8.5):
        model.box(6.0, y, 21.0, y + 7.5, top, top + 10.0, TERMINAL_BLUE)
        for x in (9.75, 17.25):
            model.cylinder(x, y + 3.75, 1.6, top + 10.0, top + 10.4, SILVER, sides=12)
    model.save("szbk07.wrl")


def xt60pw_m():
    """XT60PW-M right-angle male plug. Origin: pad 1; it faces the front (-y)."""
    model = Model()
    left, right = -4.15, 11.35
    model.box(left, -6.0, right, 1.85, 0, 8.2, XT60_YELLOW)  # body round the pins
    model.box(left + 0.4, -16.35, right - 0.4, -6.0, 0.6, 7.8, XT60_YELLOW)  # the shroud
    # The two sockets in the shroud's face, with the gold pins.
    for x in (0.0, 7.2):
        model.box(x - 2.4, -16.45, x + 2.4, -15.0, 1.8, 6.6, BLACK)
        model.box(x - 1.0, -16.5, x + 1.0, -15.0, 3.2, 5.2, GOLD)
    model.save("xt60pw_m.wrl")


def ato_fuse_holder():
    """Littelfuse 178.6165 ATO holder with a 15 A blade fuse. Origin: pad 1 (first pin)."""
    model = Model()
    model.box(-3.6, -1.75, 16.4, 4.25, 0, 10.0, BLACK)
    centre_x, centre_y = 6.4, 1.25
    model.box(centre_x - 9.55, centre_y - 2.55, centre_x + 9.55, centre_y + 2.55, 10.0, 19.5,
              FUSE_BLUE)
    model.save("ato_fuse_holder.wrl")


def main():
    esp32_board()
    gy87()
    szbk07()
    xt60pw_m()
    ato_fuse_holder()
    print("saved models in", MODEL_DIR)


if __name__ == "__main__":
    main()
