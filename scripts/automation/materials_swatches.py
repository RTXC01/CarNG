"""Generate the calibrated 4x4 PBR production texture swatch contact sheet (renders/materials/material_swatches.png)."""
from __future__ import annotations

from pathlib import Path
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[2]
TEX_DIR = ROOT / "textures" / "production"
OUT_PNG = ROOT / "renders" / "materials" / "material_swatches.png"


def build_swatch_contact_sheet(out_png: Path = OUT_PNG) -> Path:
    swatches = [
        ("Paint Orange Peel (N)", "stratos_orange_peel_n.normal.png"),
        ("Baja Dust/Chip Wear (B)", "stratos_wear_dust_b.color.png"),
        ("Paint Wear Mask (O)", "stratos_wear_paint_o.data.png"),
        ("2x2 Twill Carbon (D)", "stratos_carbon_d.color.png"),
        ("2x2 Twill Carbon (N)", "stratos_carbon_n.normal.png"),
        ("CNC Brushed Billet (N)", "stratos_brushed_n.normal.png"),
        ("Sand-Cast Alu (N)", "stratos_cast_n.normal.png"),
        ("Brake Rotor Iron (N)", "stratos_rotor_n.normal.png"),
        ("Exhaust Ti Patina (B)", "stratos_exhaust_ti_wear_b.color.png"),
        ("Exhaust Heat Wrap (N)", "stratos_heatwrap_n.normal.png"),
        ("Braided Steel AN-8 (N)", "stratos_braided_n.normal.png"),
        ("Radiator Fin Core (D)", "stratos_radiator_d.color.png"),
        ("Alcantara Perf (D)", "stratos_alcantara_perf_d.color.png"),
        ("Diamond Plate Grip (N)", "stratos_diamond_n.normal.png"),
        ("Wiper-Arc Glass Wear (O)", "stratos_glass_wear_o.data.png"),
        ("Glass Fracture (N)", "stratos_fracture_n.normal.png"),
    ]
    tile = 256
    pad = 16
    lbl_h = 26
    cols, rows = 4, 4
    W = pad + cols * (tile + pad)
    H = pad + rows * (tile + lbl_h + pad) + 34
    sheet = Image.new("RGB", (W, H), (22, 24, 28))
    draw = ImageDraw.Draw(sheet)
    draw.text(
        (pad, 10),
        "STRATOS PHASE 11 · ORIGINAL PBR v1.5 PRODUCTION TEXTURE SWATCHES (16 OF 64 MAPS)",
        fill=(235, 238, 242),
    )

    for idx, (label, fname) in enumerate(swatches):
        r, c = divmod(idx, cols)
        x = pad + c * (tile + pad)
        y = 40 + r * (tile + lbl_h + pad)
        im = Image.open(TEX_DIR / fname).convert("RGB").resize((tile, tile), Image.Resampling.LANCZOS)
        sheet.paste(im, (x, y))
        draw.rectangle([x, y, x + tile - 1, y + tile - 1], outline=(78, 84, 94), width=1)
        draw.text((x + 4, y + tile + 5), label, fill=(220, 224, 230))

    out_png.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out_png, format="PNG", optimize=True)
    print(f"Wrote {out_png.relative_to(ROOT)} ({W}x{H})")
    return out_png


if __name__ == "__main__":
    build_swatch_contact_sheet()
