"""Original 1k cockpit atlas. Static identity and stage card until Phase 12."""
from math import cos, radians, sin
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parents[2] / "mod/vehicles/stratos/stratos_instruments.png"


def paint():
    im = Image.new("RGB", (2048, 2048), "#07131c")
    d = ImageDraw.Draw(im)
    amber, ice, white = "#ff721f", "#65eaff", "#f0f8ff"

    def label(x, y, string, size, color, italic=False):
        font = ImageFont.truetype("arialbi.ttf" if italic else "arialbd.ttf", size * 2)
        d.text((x * 2, y * 2), string, font=font, anchor="mm", fill=color)

    def line(points, color, width=2):
        d.line([(x * 2, y * 2) for x, y in points], color, width * 2, joint="curve")

    # Driver display. Deliberately omit simulated readouts.
    for i in range(31):
        x = i * 31 + 55
        line([(x, 74), (x + 16, 43)], ice if i < 24 else amber, 15)
    for x in (100, 152, 204):
        line([(x, 208), (x + 58, 121)], amber, 34)
    label(599, 170, "STRATOS", 125, white, True)
    line([(52, 256), (304, 256), (326, 279), (702, 279), (724, 256), (974, 256)], "#287296", 4)
    label(514, 249, "P R E R U N N E R", 26, ice)
    # Co-driver route card. Local contours and a marked route on a square grid.
    for x in range(20, 1024, 56):
        line([(x, 362), (x, 810)], "#132d39")
    for y in range(368, 818, 56):
        line([(0, y), (1024, y)], "#132d39")
    for i in range(24):
        line([(i * 44 + 48 * sin(y / 51 + i / 3) + 32 * cos(y / 29), y)
              for y in range(360, 812, 3)], "#214351", 2)
    route = [(75, 712), (195, 687), (241, 602), (405, 649), (505, 620),
             (532, 527), (713, 536), (756, 612), (891, 511), (962, 528)]
    line(route, "#0b1720", 22)
    line(route, amber, 11)
    for i, (x, y) in enumerate(route[::3]):
        d.ellipse((2*x-23, 2*y-23, 2*x+23, 2*y+23), fill=white, outline=amber, width=6)
        label(x, y - 33, "%02d" % (i + 1), 27, white)
    d.rectangle((0, 710, 2048, 878), fill="#102535")
    label(215, 398, "BAJA    /    STAGE  01", 38, white, True)
    label(854, 398, "ROADBOOK", 30, ice)
    label(796, 751, "STRATOS    /    NAV", 32, ice, True)
    # Analog RPM scale under the separate needle and raised ticks.
    for k in range(8):
        a = radians(-120 + k * 240 / 7)
        label(108 + 53 * sin(a), 917 - 53 * cos(a), str(k), 22, white if k < 6 else amber)
    label(108, 955, "x1000", 12, ice)
    return im.resize((1024, 1024), Image.Resampling.LANCZOS)


if __name__ == "__main__":
    paint().save(OUT)
