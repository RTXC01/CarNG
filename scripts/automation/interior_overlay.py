"""Project the Phase 09 occupant proxies onto the matching orthographic section."""
import json
from math import radians, tan
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

root = Path(__file__).resolve().parents[2]
folder = root / "renders/interior"
erg = json.loads((root / "engineering/interior/interior_spec.json").read_text())["ergonomics"]
review = json.loads((root / "tests/validation/interior_mesh.json").read_text())["ergonomics_and_clearances"]
occ = json.loads((root / "engineering/hardpoints.json").read_text())["occupant"]
im = Image.open(folder / "cockpit_side_section.png").convert("RGB")
d = ImageDraw.Draw(im, "RGBA")
scale = im.width / 2.15
font = ImageFont.truetype("arialbd.ttf", 20)


def project(p):
    return round(im.width / 2 + scale * (p[1] - 1.32)), round(im.height / 2 - scale * (p[2] - 1.24))


def proxy(point, ry, rz):
    x, y = project(point)
    d.ellipse((x-scale*ry, y-scale*rz, x+scale*ry, y+scale*rz),
              fill=(0, 188, 240, 56), outline="#75eaff", width=3)


eye = erg["driver_eye_m"]
knee = review["knee_clearances"]["L"]["knee_pos_m"]
proxy(erg["helmet_center_L_m"], *erg["helmet_radii_m"][1:])
proxy(knee, occ["knee_radius"], occ["knee_radius"])
d.line([project(p) for p in (erg["driver_hip_m"], knee, occ["ankle"])], "#76edff", 5)
for ang in (-review["eyeline"]["first_downward_deg"], 0, review["eyeline"]["first_upward_clear_deg"]):
    px, py = project(eye)
    d.line([(px, py), (0, py-px*tan(radians(ang)))], "#ff993e", 3)
d.ellipse((px-6, py-6, px+6, py+6), fill="white")
d.rectangle((0, im.height-50, im.width, im.height), fill=(7, 18, 30, 230))
d.text((24, im.height-37), "DRIVER   /   Helmet, hip, knee and ankle projections", font=font, fill="#76edff")
sight = review["eyeline"]
angles = f"+{sight['first_upward_clear_deg']} deg     Horizon     -{sight['first_downward_deg']} deg"
d.text((654, im.height-37), "SIGHTLINES   /   " + angles, font=font, fill="#ff993e")
im.save(folder / "occupant_overlay.png")
