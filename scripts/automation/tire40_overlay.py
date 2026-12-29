"""Dimension overlay for the two orthographic Blender views. Requires Pillow."""
import json
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

root = Path(__file__).resolve().parents[2]
folder = root / "renders/tire40"
spec = json.loads((root / "engineering/vehicle_spec.json").read_text())["tire_study_40"]
profile = Image.open(folder / "03_profile.png").convert("RGB")
crown = Image.open(folder / "02_crown.png").convert("RGB")
n = profile.height
assert n == profile.width == crown.height == 1600 and crown.width == 800
canvas = Image.new("RGB", (2400,n))
canvas.paste(profile)
canvas.paste(crown,(n,0))
draw = ImageDraw.Draw(canvas)
font = ImageFont.truetype("arialbd.ttf",38)
fine = ImageFont.truetype("arial.ttf",30)
scale = n / 1.16
r = spec["diameter"]*scale/2
w = spec["section"]*scale/2
b = spec["bead"]*scale/2
paper = "#ffffff"
dark = "#14191e"
accent = "#ff902e"


def tag(x,y,label,face=font):
    x0,y0,x1,y1 = draw.textbbox((x,y),label,font=face,anchor="mm")
    draw.rounded_rectangle((x0-20,y0-14,x1+20,y1+14),6,fill=dark)
    draw.text((x,y),label,font=face,fill=paper,anchor="mm")


def dim(x,y,length,vertical=False):
    for s in (-1,1):
        a,b = (x,y+s*length) if vertical else (x+s*length,y)
        draw.line((x,y,a,b),fill=accent,width=4)
        draw.line((a-10,b+10,a+10,b-10),fill=accent,width=5)


for s in (-1,1):
    draw.line((65,800+s*r,800,800+s*r),fill=paper,width=2)
    draw.line((2000+s*w,800,2000+s*w,1495),fill=paper,width=2)
dim(66,800,r,True)
tag(190,800,f'{spec["diameter"]*1000:,.0f} mm')
dim(2000,1495,w)
tag(2000,1495,f'{spec["section"]*1000:.1f} mm')
for a in range(0,360,4):
    draw.arc((800-b,800-b,800+b,800+b),a,a+2,fill=accent,width=3)
dim(800,800,b)
tag(800,800,f'{spec["bead"]*1000:.1f} mm')
tag(800,875,"BEAD SEAT",fine)
tag(1998,73,"40 x 12.50 R17")
canvas.save(folder / "07_dimensions.png")
