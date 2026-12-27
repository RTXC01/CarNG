"""Phase 07 calibrated 4-view concept comparison overlay & plan-width landmark measurement.

Reads `builds/exterior/masks/{side,front,rear,top}.png` (160 px/m) and
`renders/exterior/{side,front,rear,top}_ortho.png` alongside `references/calibrated/*.png`,
measures exact plan-width deltas at columns 102 (nose), 455 (waist), and 868 (tail) to prove
resolution of the Phase 02/03 blockout plan offsets (+15 px nose, +2 px tail), writes
`tests/validation/exterior_plan.json`, and saves a 4-panel comparison plate to
`renders/exterior/overlay_4view.png`.
"""

from __future__ import annotations

import json
from pathlib import Path
from PIL import Image, ImageChops, ImageDraw, ImageEnhance, ImageFilter, ImageFont

ROOT = Path(__file__).resolve().parents[2]
VSPEC = json.loads((ROOT / "engineering" / "vehicle_spec.json").read_text(encoding="utf-8"))
BLOCKOUT_PLAN = json.loads((ROOT / "tests" / "validation" / "plan.json").read_text(encoding="utf-8"))
MASKS_DIR = ROOT / "builds" / "exterior" / "masks"
RENDERS_DIR = ROOT / "renders" / "exterior"
PLAN_OUT = ROOT / "tests" / "validation" / "exterior_plan.json"
OVERLAY_OUT = RENDERS_DIR / "overlay_4view.png"


def font(size: int, bold: bool = False):
    return ImageFont.truetype("arialbd.ttf" if bold else "arial.ttf", size)


def silhouette(path: Path) -> Image.Image:
    return Image.open(path).getchannel("A").point(lambda i: 255 if i > 100 else 0)


def contour(mask: Image.Image) -> Image.Image:
    return ImageChops.subtract(mask.filter(ImageFilter.MaxFilter(3)), mask.filter(ImageFilter.MinFilter(3)))


def build_overlay() -> dict:
    ppm = int(VSPEC["view"]["ppm"])
    plates: dict[str, Image.Image] = {}
    landmarks: dict[str, dict] = {}

    for name in ("side", "top", "front", "rear"):
        ref = Image.open(ROOT / "references" / "calibrated" / f"{name}.png").convert("RGB")
        rendered = Image.open(RENDERS_DIR / f"{name}_ortho.png").convert("RGB")
        mask = silhouette(MASKS_DIR / f"{name}.png")
        assert ref.size == rendered.size == mask.size, f"Size mismatch in {name}: {ref.size} vs {rendered.size} vs {mask.size}"

        rim = contour(mask)
        plate = ImageEnhance.Color(ref).enhance(0.55)
        plate = Image.blend(plate, Image.composite(rendered, plate, mask), 0.24)
        plate.paste((0, 145, 175), mask=rim)

        d = ImageDraw.Draw(plate)
        d.text((16, 12), f"{name.upper()}  •  PHASE 07 EXTERIOR", font=font(16, True), fill="#1f2933")
        d.text((16, plate.height - 32), "Calibrated concept + cyan production contour (160 px/m)", font=font(13), fill="#006d7d")

        # 1 m scale bar
        w, h = plate.size
        for dy in (0, 1):
            d.line((w - 18 - ppm, h - 18 + dy, w - 18, h - 18 + dy), fill="#111111")
        d.text((w - 18, h - 38), "1.0 m", font=font(13, True), fill="#111111", anchor="ra")

        if name == "top":
            for col_x, c_start, c_end, label in [
                (102, 109, 381, "NOSE"),
                (455, 72, 416, "WAIST"),
                (868, 88, 391, "TAIL"),
            ]:
                bbox = mask.crop((col_x, 0, col_x + 1, h)).getbbox()
                assert bbox is not None, f"Empty top mask at column {col_x}"
                m_start, m_end = int(bbox[1]), int(bbox[3] - 1)
                delta_px = (m_end - m_start) - (c_end - c_start)
                old_delta = int(BLOCKOUT_PLAN[str(col_x)]["complete_width_delta_px"])
                landmarks[str(col_x)] = {
                    "landmark": label.lower(),
                    "concept_rows": [c_start, c_end],
                    "phase07_rows": [m_start, m_end],
                    "phase07_width_delta_px": delta_px,
                    "phase02_blockout_delta_px": old_delta,
                    "delta_mm": round(delta_px * 1000.0 / ppm, 2),
                }
                for y_mark in (c_start, c_end):
                    d.line((col_x - 5, y_mark, col_x + 5, y_mark), fill="#c92a2a", width=2)
                    d.line((col_x, y_mark - 5, col_x, y_mark + 5), fill="#c92a2a", width=2)
                tx = col_x + 8 if col_x < 700 else col_x - 165
                d.text((tx, max(36, c_start - 20)), f"{label}: {delta_px:+d}px (was {old_delta:+d}px)", font=font(12, True), fill="#862e9c")

        plates[name] = plate

    # Compose 2x2 calibrated overview plate (side+top left/right? Actually top row: side + front; bottom row: top + rear)
    pad = 16
    hdr = 44
    col_w_l = plates["side"].width
    col_w_r = plates["front"].width
    row_h = plates["side"].height
    canvas_w = pad * 3 + col_w_l + col_w_r
    canvas_h = hdr + pad * 3 + row_h * 2
    canvas = Image.new("RGB", (canvas_w, canvas_h), (24, 28, 34))
    dc = ImageDraw.Draw(canvas)
    dc.text(
        (pad, 12),
        "PROJECT STRATOS  •  PHASE 07 PRODUCTION EXTERIOR vs CALIBRATED 160 PX/M CONCEPT PLATES",
        font=font(18, True),
        fill="#eceff4",
    )
    canvas.paste(plates["side"], (pad, hdr + pad))
    canvas.paste(plates["front"], (pad * 2 + col_w_l, hdr + pad))
    canvas.paste(plates["top"], (pad, hdr + pad * 2 + row_h))
    canvas.paste(plates["rear"], (pad * 2 + col_w_l, hdr + pad * 2 + row_h))
    OVERLAY_OUT.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(OVERLAY_OUT)

    PLAN_OUT.parent.mkdir(parents=True, exist_ok=True)
    PLAN_OUT.write_text(json.dumps(landmarks, indent=2) + "\n", encoding="utf-8", newline="\r\n")
    return landmarks


if __name__ == "__main__":
    lm = build_overlay()
    print("Calibrated Phase 07 plan landmarks:", json.dumps(lm, indent=2))
