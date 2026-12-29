"""Generate original Phase 11 PBR v1.5 textures, BeamNG materials, skins, and configs for Project Stratos.

Maintains clean separation between high-res source masters (`textures/source/`), baked
game-ready production maps (`textures/production/`), and BeamNG mod deployment
(`mod/vehicles/stratos/textures/` + additive JSON/JBeam/PC files). Never modifies any
frozen Phase 01-10 assets.
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

ROOT = Path(__file__).resolve().parents[2]
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
MOD_TEX_DIR = MOD_DIR / "textures"
SRC_TEX_DIR = ROOT / "textures" / "source"
PROD_TEX_DIR = ROOT / "textures" / "production"
SPEC_PATH = ROOT / "engineering" / "materials" / "materials_spec.json"
DEPLOY_DIR = Path.home() / "AppData/Local/BeamNG/BeamNG.drive/current/mods/unpacked/stratos/vehicles/stratos"

sys.path.insert(0, str(ROOT / "scripts" / "automation"))


# ---------------------------------------------------------------------------
# Deterministic periodic noise & normal-map helpers (guaranteed 0-seam wrap)
# ---------------------------------------------------------------------------

def _periodic_value_noise(size: int, grid: int, rng: np.random.Generator) -> np.ndarray:
    """Bilinear-bicubic smooth periodic noise on [0, 1] with exact edge wrap."""
    base = rng.random((grid, grid), dtype=np.float32)
    coords = np.linspace(0.0, float(grid), size, endpoint=False, dtype=np.float32)
    i0 = np.floor(coords).astype(np.int32) % grid
    i1 = (i0 + 1) % grid
    f = coords - np.floor(coords)
    # Quintic Perlin fade curve for C2 continuity across tile boundaries
    u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0)
    ux = u[None, :]
    uy = u[:, None]
    v00 = base[np.ix_(i0, i0)]
    v10 = base[np.ix_(i0, i1)]
    v01 = base[np.ix_(i1, i0)]
    v11 = base[np.ix_(i1, i1)]
    top = v00 * (1.0 - ux) + v10 * ux
    bot = v01 * (1.0 - ux) + v11 * ux
    return top * (1.0 - uy) + bot * uy


def _periodic_fbm(size: int, octaves: list[tuple[int, float]], seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    acc = np.zeros((size, size), dtype=np.float32)
    w_sum = 0.0
    for g, w in octaves:
        acc += w * _periodic_value_noise(size, g, rng)
        w_sum += w
    return np.clip(acc / max(w_sum, 1e-6), 0.0, 1.0)


def _height_to_normal(height: np.ndarray, strength: float, wrap: bool = True) -> np.ndarray:
    """Convert scalar heightfield [0, 1] into tangent-space RGB normal uint8 array."""
    h = height.astype(np.float32)
    if wrap:
        dx = (np.roll(h, -1, axis=1) - np.roll(h, 1, axis=1)) * 0.5
        dy = (np.roll(h, -1, axis=0) - np.roll(h, 1, axis=0)) * 0.5
    else:
        dx = np.gradient(h, axis=1)
        dy = np.gradient(h, axis=0)
    nx = -dx * strength
    ny = -dy * strength
    nz = np.ones_like(h, dtype=np.float32)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-12)
    rgb = np.stack([(nx * inv) * 0.5 + 0.5, (ny * inv) * 0.5 + 0.5, (nz * inv) * 0.5 + 0.5], axis=-1)
    return np.clip(np.rint(rgb * 255.0), 0, 255).astype(np.uint8)


def _to_rgb_u8(arr: np.ndarray) -> np.ndarray:
    if arr.ndim == 2:
        arr = np.repeat(arr[:, :, None], 3, axis=2)
    return np.clip(np.rint(arr * 255.0), 0, 255).astype(np.uint8)


def _save_png(arr: np.ndarray, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    mode = "RGB" if arr.ndim == 3 and arr.shape[2] == 3 else "L"
    Image.fromarray(arr, mode=mode).save(path, format="PNG", optimize=True)


def _save_pair(src_arr: np.ndarray, src_name: str, prod_name: str, prod_size: tuple[int, int]) -> None:
    """Write editable master to textures/source and downsampled production map to textures/production + mod."""
    src_path = SRC_TEX_DIR / src_name
    _save_png(src_arr, src_path)
    im = Image.fromarray(src_arr, mode="RGB" if src_arr.ndim == 3 else "L")
    if im.size != prod_size:
        im = im.resize(prod_size, Image.Resampling.LANCZOS)
    PROD_TEX_DIR.mkdir(parents=True, exist_ok=True)
    MOD_TEX_DIR.mkdir(parents=True, exist_ok=True)
    im.save(PROD_TEX_DIR / prod_name, format="PNG", optimize=True)
    im.save(MOD_TEX_DIR / prod_name, format="PNG", optimize=True)


# ---------------------------------------------------------------------------
# Procedural PBR Texture Generators (100% original, deterministic)
# ---------------------------------------------------------------------------

def generate_all_textures() -> list[str]:
    """Generate all source masters and production PBR maps; return sorted list of production filenames."""
    produced: list[str] = []

    def emit(src_arr: np.ndarray, stem: str, suffix: str, prod_size: tuple[int, int] = (512, 512)) -> None:
        src_name = f"{stem}_src.png"
        prod_name = f"{stem}.{suffix}.png"
        _save_pair(src_arr, src_name, prod_name, prod_size)
        produced.append(prod_name)

    # 1. Color palette masks (pure R for Paint Slot 1, pure G for Paint Slot 2)
    mask_r = np.zeros((64, 64, 3), dtype=np.uint8)
    mask_r[:, :, 0] = 255
    emit(mask_r, "stratos_palette_r", "color", (64, 64))

    mask_g = np.zeros((64, 64, 3), dtype=np.uint8)
    mask_g[:, :, 1] = 255
    emit(mask_g, "stratos_palette_g", "color", (64, 64))

    # 2. Automotive clearcoat orange-peel normal & metallic flake maps (1024 -> 512)
    S = 1024
    peel_h = _periodic_fbm(S, [(16, 0.45), (32, 0.35), (64, 0.20)], seed=1101)
    emit(_height_to_normal(peel_h, strength=1.8), "stratos_orange_peel_n", "normal", (512, 512))

    rng = np.random.default_rng(1102)
    flake = rng.normal(0.5, 0.14, (S, S)).astype(np.float32)
    flake_r = np.clip(0.20 + 0.08 * (flake - 0.5) + 0.03 * (peel_h - 0.5), 0.12, 0.34)
    emit(_to_rgb_u8(flake_r), "stratos_paint_flake_r", "data", (512, 512))
    cc_clean = np.clip(0.94 + 0.04 * (peel_h - 0.5), 0.88, 1.0)
    emit(_to_rgb_u8(cc_clean), "stratos_paint_cc", "data", (512, 512))

    # 3. Baja desert wear & sand-blasted stone-chip maps (1024 -> 1024 for macro fidelity)
    wear_macro = _periodic_fbm(S, [(4, 0.42), (8, 0.28), (16, 0.18), (48, 0.12)], seed=1103)
    wear_grit = _periodic_fbm(S, [(32, 0.45), (96, 0.35), (192, 0.20)], seed=1104)
    # Desert dust/primer base substrate (warm Mojave sand/slate dust)
    dust_rgb = np.stack([
        np.clip(0.46 + 0.18 * wear_macro + 0.06 * wear_grit, 0.0, 1.0),
        np.clip(0.39 + 0.15 * wear_macro + 0.05 * wear_grit, 0.0, 1.0),
        np.clip(0.31 + 0.11 * wear_macro + 0.04 * wear_grit, 0.0, 1.0),
    ], axis=-1)
    emit(_to_rgb_u8(dust_rgb), "stratos_wear_dust_b", "color", (1024, 1024))
    emit(_height_to_normal(0.6 * wear_grit + 0.4 * wear_macro, strength=4.2), "stratos_wear_dust_n", "normal", (1024, 1024))
    dust_r = np.clip(0.80 + 0.14 * wear_grit, 0.72, 0.96)
    emit(_to_rgb_u8(dust_r), "stratos_wear_dust_r", "data", (1024, 1024))

    # Paint wear opacity mask (1.0 = intact paint, lower = chipped/dusted substrate showing through)
    chips = _periodic_fbm(S, [(16, 0.35), (64, 0.40), (128, 0.25)], seed=1105)
    # Scattered sharp stone chips + broad hazy dust trails
    chip_mask = np.where(chips > 0.74, np.clip(1.0 - (chips - 0.74) * 4.5, 0.18, 1.0), 1.0)
    dust_haze = np.clip(1.0 - 0.36 * np.clip((wear_macro - 0.46) / 0.54, 0.0, 1.0), 0.58, 1.0)
    paint_wear_o = np.clip(chip_mask * dust_haze, 0.15, 1.0)
    emit(_to_rgb_u8(paint_wear_o), "stratos_wear_paint_o", "data", (1024, 1024))
    paint_wear_cc = np.clip(0.28 + 0.54 * paint_wear_o - 0.18 * wear_grit, 0.12, 0.86)
    emit(_to_rgb_u8(paint_wear_cc), "stratos_wear_paint_cc", "data", (1024, 1024))

    # 4. Authentic 2x2 diagonal twill carbon-fiber weave (1024 -> 512)
    cells = 16  # 4 full 4x4 twill repeats per tile
    u = np.linspace(0.0, float(cells), S, endpoint=False, dtype=np.float32)
    gx, gy = np.meshgrid(u, u)
    ix = np.floor(gx).astype(np.int32)
    iy = np.floor(gy).astype(np.int32)
    fx = gx - ix
    fy = gy - iy
    # 2x2 twill pattern: (ix + iy) % 4 in {0, 1} => warp on top, {2, 3} => weft on top
    phase = (ix + iy) % 4
    is_warp = (phase < 2)
    # Smooth tow dome profile along & across each filament bundle
    warp_h = np.sin(fx * math.pi) ** 0.75 * (0.72 + 0.28 * np.sin(fy * math.pi))
    weft_h = np.sin(fy * math.pi) ** 0.75 * (0.72 + 0.28 * np.sin(fx * math.pi))
    # Add fine parallel micro-filament striations along tow axis
    fil_x = 0.04 * np.sin(fx * math.tau * 8.0)
    fil_y = 0.04 * np.sin(fy * math.tau * 8.0)
    carb_h = np.where(is_warp, warp_h + fil_x, weft_h + fil_y).astype(np.float32)
    carb_h = np.clip(carb_h, 0.0, 1.0)
    # Alternating anisotropic tonal reflection between warp & weft tows
    carb_tone = np.where(is_warp, 0.19 + 0.16 * warp_h, 0.11 + 0.12 * weft_h)
    carb_rgb = np.stack([carb_tone * 0.96, carb_tone * 0.99, carb_tone * 1.05], axis=-1)
    emit(_to_rgb_u8(carb_rgb), "stratos_carbon_d", "color", (512, 512))
    emit(_height_to_normal(carb_h, strength=5.5), "stratos_carbon_n", "normal", (512, 512))
    carb_r = np.where(is_warp, 0.22 + 0.10 * (1.0 - warp_h), 0.30 + 0.12 * (1.0 - weft_h))
    emit(_to_rgb_u8(carb_r), "stratos_carbon_r", "data", (512, 512))
    carb_ao = np.clip(0.55 + 0.45 * carb_h, 0.45, 1.0)
    emit(_to_rgb_u8(carb_ao), "stratos_carbon_ao", "data", (512, 512))

    # 5. Industrial satin powdercoat stipple (frame, trim, gunmetal) (1024 -> 512)
    pc_h = _periodic_fbm(S, [(24, 0.30), (64, 0.40), (128, 0.30)], seed=1106)
    emit(_to_rgb_u8(0.94 + 0.06 * pc_h), "stratos_powdercoat_d", "color", (512, 512))
    emit(_height_to_normal(pc_h, strength=3.6), "stratos_powdercoat_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.36 + 0.16 * pc_h), "stratos_powdercoat_r", "data", (512, 512))

    # 6. Directional CNC brushed billet aluminum & anodized metal (1024 -> 512)
    rng_b = np.random.default_rng(1107)
    row_streaks = rng_b.normal(0.5, 0.18, (S, 1)).astype(np.float32)
    fine_aniso = _periodic_fbm(S, [(8, 0.35), (32, 0.40), (128, 0.25)], seed=1108)
    # Stretch horizontally for directional CNC machining grain
    aniso_h = np.clip(0.55 * row_streaks + 0.30 * np.roll(fine_aniso, 17, axis=1) + 0.15 * fine_aniso, 0.0, 1.0)
    aniso_h = 0.5 * aniso_h + 0.5 * np.roll(aniso_h, 2, axis=1)
    emit(_to_rgb_u8(0.95 + 0.05 * aniso_h), "stratos_brushed_d", "color", (512, 512))
    emit(_height_to_normal(aniso_h, strength=2.4), "stratos_brushed_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.20 + 0.14 * aniso_h), "stratos_brushed_r", "data", (512, 512))

    # 7. Sand-cast aluminum & forged dark steel (1024 -> 512)
    cast_h = _periodic_fbm(S, [(16, 0.25), (48, 0.35), (128, 0.40)], seed=1109)
    emit(_to_rgb_u8(0.78 + 0.20 * cast_h), "stratos_cast_d", "color", (512, 512))
    emit(_height_to_normal(cast_h, strength=4.8), "stratos_cast_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.38 + 0.20 * (1.0 - cast_h)), "stratos_cast_r", "data", (512, 512))
    emit(_to_rgb_u8(0.72 + 0.28 * cast_h), "stratos_cast_ao", "data", (512, 512))

    # 8. Swept brake rotor cast-iron scoring (1024 -> 512)
    t_lin = np.linspace(0.0, math.tau, S, endpoint=False, dtype=np.float32)
    grooves = 0.5 + 0.25 * np.sin(t_lin * 44.0) + 0.15 * np.sin(t_lin * 113.0 + 0.8) + 0.10 * np.sin(t_lin * 211.0)
    rotor_h = np.clip(0.70 * grooves[:, None] + 0.30 * _periodic_fbm(S, [(16, 0.5), (64, 0.5)], seed=1110), 0.0, 1.0)
    emit(_to_rgb_u8(0.78 + 0.18 * rotor_h), "stratos_rotor_d", "color", (512, 512))
    emit(_height_to_normal(rotor_h, strength=4.0), "stratos_rotor_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.24 + 0.18 * (1.0 - rotor_h)), "stratos_rotor_r", "data", (512, 512))

    # 9. Heat-cycled titanium exhaust (factory straw tint + Baja warm bronze/straw with localized directional violet weld bands)
    ti_wave = _periodic_fbm(S, [(4, 0.55), (12, 0.30), (32, 0.15)], seed=1111)
    ti_clean_rgb = np.stack([
        np.clip(0.79 + 0.09 * ti_wave, 0.0, 1.0),
        np.clip(0.73 + 0.06 * ti_wave, 0.0, 1.0),
        np.clip(0.67 - 0.05 * ti_wave, 0.0, 1.0),
    ], axis=-1)
    emit(_to_rgb_u8(ti_clean_rgb), "stratos_exhaust_ti_b", "color", (512, 512))
    # Directional heat-cycling bands along pipe axis (integer 2-cycle & 1-cycle periodicity for 0-seam wrap)
    ty = np.linspace(0.0, math.tau * 2.0, S, endpoint=False, dtype=np.float32)[:, None]
    heat_band = np.clip((np.sin(ty + 1.6 * ti_wave) - 0.68) / 0.32, 0.0, 1.0) ** 1.4
    straw = np.clip(0.5 + 0.5 * np.sin(ty * 0.5 + 2.2 * ti_wave), 0.0, 1.0)
    ti_wear_rgb = np.stack([
        np.clip(0.76 + 0.08 * straw - 0.24 * heat_band, 0.0, 1.0),
        np.clip(0.67 + 0.05 * straw - 0.28 * heat_band, 0.0, 1.0),
        np.clip(0.54 - 0.06 * straw + 0.26 * heat_band, 0.0, 1.0),
    ], axis=-1)
    emit(_to_rgb_u8(ti_wear_rgb), "stratos_exhaust_ti_wear_b", "color", (512, 512))

    # 10. Woven diagonal fiberglass/basalt exhaust heat wrap (1024 -> 512)
    hw_u = np.linspace(0.0, 24.0, S, endpoint=False, dtype=np.float32)
    hx, hy = np.meshgrid(hw_u, hw_u)
    diag = (hx + hy)
    wrap_band = 0.5 + 0.5 * np.sin(diag * math.tau * 0.5)
    weave_fine = 0.5 + 0.25 * np.sin(hx * math.tau * 4.0) + 0.25 * np.sin(hy * math.tau * 4.0)
    hw_h = np.clip(0.55 * wrap_band + 0.35 * weave_fine + 0.10 * _periodic_fbm(S, [(32, 1.0)], seed=1112), 0.0, 1.0)
    emit(_to_rgb_u8(0.74 + 0.22 * hw_h), "stratos_heatwrap_d", "color", (512, 512))
    emit(_height_to_normal(hw_h, strength=5.0), "stratos_heatwrap_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.76 + 0.16 * (1.0 - hw_h)), "stratos_heatwrap_r", "data", (512, 512))

    # 11. Braided stainless steel AN-8 fuel line weave (1024 -> 512)
    bu = np.linspace(0.0, 32.0, S, endpoint=False, dtype=np.float32)
    bx, by = np.meshgrid(bu, bu)
    d1 = np.abs(np.sin((bx + by) * math.pi * 0.5))
    d2 = np.abs(np.sin((bx - by) * math.pi * 0.5))
    braid_h = np.maximum(d1, d2) ** 0.7
    emit(_to_rgb_u8(0.70 + 0.28 * braid_h), "stratos_braided_d", "color", (512, 512))
    emit(_height_to_normal(braid_h, strength=6.0), "stratos_braided_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.28 + 0.22 * (1.0 - braid_h)), "stratos_braided_r", "data", (512, 512))

    # 12. Louvered aluminum radiator & charge-cooler fin core (1024 -> 512)
    ru = np.linspace(0.0, 32.0, S, endpoint=False, dtype=np.float32)
    rx, ry = np.meshgrid(ru, ru)
    tubes = (np.abs(np.sin(ry * math.pi * 0.5)) > 0.85).astype(np.float32)
    fins = np.abs(np.sin(rx * math.pi * 2.0 + 0.6 * np.sin(ry * math.pi * 0.5)))
    rad_h = np.clip(np.maximum(tubes * 0.95, fins * 0.72), 0.0, 1.0)
    emit(_to_rgb_u8(0.45 + 0.45 * rad_h), "stratos_radiator_d", "color", (512, 512))
    emit(_height_to_normal(rad_h, strength=6.5), "stratos_radiator_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.36 + 0.28 * (1.0 - rad_h)), "stratos_radiator_r", "data", (512, 512))
    emit(_to_rgb_u8(0.35 + 0.65 * rad_h), "stratos_radiator_ao", "data", (512, 512))

    # 13. Vulcanized Baja tire & EPDM rubber grain + Baja desert dust tire patina
    rub_h = _periodic_fbm(S, [(24, 0.25), (64, 0.35), (160, 0.40)], seed=1113)
    emit(_to_rgb_u8(0.84 + 0.14 * rub_h), "stratos_rubber_d", "color", (512, 512))
    emit(_height_to_normal(rub_h, strength=4.2), "stratos_rubber_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.78 + 0.14 * rub_h), "stratos_rubber_r", "data", (512, 512))
    # Dusty desert tire albedo & ultra-matte roughness (dark vulcanized rubber with Mojave sand dust)
    rub_dust_f = np.clip(0.24 + 0.52 * wear_macro + 0.14 * rub_h, 0.0, 1.0)
    rub_wear_rgb = np.stack([
        0.12 + 0.21 * rub_dust_f,
        0.115 + 0.18 * rub_dust_f,
        0.11 + 0.13 * rub_dust_f,
    ], axis=-1)
    emit(_to_rgb_u8(rub_wear_rgb), "stratos_rubber_wear_b", "color", (512, 512))
    emit(_to_rgb_u8(0.86 + 0.10 * rub_dust_f), "stratos_rubber_wear_r", "data", (512, 512))

    # 14. Anti-glare Alcantara micro-suede & perforated Alcantara seat centers (1024 -> 512)
    alc_h = _periodic_fbm(S, [(16, 0.20), (64, 0.35), (192, 0.45)], seed=1114)
    emit(_to_rgb_u8(0.82 + 0.16 * alc_h), "stratos_alcantara_d", "color", (512, 512))
    emit(_height_to_normal(alc_h, strength=3.4), "stratos_alcantara_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.89 + 0.08 * alc_h), "stratos_alcantara_r", "data", (512, 512))

    # Perforated Alcantara (staggered micro-holes for seat center inserts)
    pu = np.linspace(0.0, 32.0, S, endpoint=False, dtype=np.float32)
    px, py = np.meshgrid(pu, pu)
    stagger = ((np.floor(py).astype(np.int32) & 1) * 0.5)
    dx_p = ((px + stagger) % 1.0) - 0.5
    dy_p = (py % 1.0) - 0.5
    rad_p = np.sqrt(dx_p * dx_p + dy_p * dy_p)
    hole = np.clip((rad_p - 0.16) / 0.08, 0.0, 1.0)
    perf_h = np.clip(hole * (0.78 + 0.22 * alc_h), 0.0, 1.0)
    emit(_to_rgb_u8(0.32 + 0.62 * perf_h), "stratos_alcantara_perf_d", "color", (512, 512))
    emit(_height_to_normal(perf_h, strength=5.2), "stratos_alcantara_perf_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.40 + 0.60 * hole), "stratos_alcantara_perf_ao", "data", (512, 512))

    # 15. Ribbed herringbone FIA nylon harness & limit-strap webbing (1024 -> 512)
    wu = np.linspace(0.0, 32.0, S, endpoint=False, dtype=np.float32)
    wx, wy = np.meshgrid(wu, wu)
    zig = np.abs((wx % 2.0) - 1.0)
    web_h = 0.5 + 0.35 * np.sin((wy * 2.0 + zig * 2.0) * math.pi) + 0.15 * np.sin(wx * math.tau * 3.0)
    web_h = np.clip(web_h, 0.0, 1.0)
    emit(_to_rgb_u8(0.76 + 0.22 * web_h), "stratos_webbing_d", "color", (512, 512))
    emit(_height_to_normal(web_h, strength=4.5), "stratos_webbing_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.76 + 0.14 * (1.0 - web_h)), "stratos_webbing_r", "data", (512, 512))

    # 16. Raised aluminum diamond-plate footwell floor grip (1024 -> 512)
    du = np.linspace(0.0, 16.0, S, endpoint=False, dtype=np.float32)
    dx_g, dy_g = np.meshgrid(du, du)
    ix_d = np.floor(dx_g).astype(np.int32)
    iy_d = np.floor(dy_g).astype(np.int32)
    cx_d = (dx_g - ix_d) - 0.5
    cy_d = (dy_g - iy_d) - 0.5
    alt = ((ix_d + iy_d) & 1) == 0
    # 45-degree rotated oval lozenges alternating orthogonal directions
    r1 = np.where(alt, (cx_d + cy_d) * 0.7071, (cx_d - cy_d) * 0.7071)
    r2 = np.where(alt, (cx_d - cy_d) * 0.7071, (cx_d + cy_d) * 0.7071)
    ell = (r1 / 0.36) ** 2 + (r2 / 0.11) ** 2
    bump = np.clip(1.0 - ell, 0.0, 1.0) ** 0.6
    dia_h = np.clip(0.15 + 0.80 * bump + 0.05 * aniso_h, 0.0, 1.0)
    emit(_to_rgb_u8(0.72 + 0.26 * dia_h), "stratos_diamond_d", "color", (512, 512))
    emit(_height_to_normal(dia_h, strength=6.0), "stratos_diamond_n", "normal", (512, 512))
    emit(_to_rgb_u8(0.56 - 0.24 * bump), "stratos_diamond_r", "data", (512, 512))
    emit(_to_rgb_u8(0.65 + 0.35 * dia_h), "stratos_diamond_ao", "data", (512, 512))

    # 17. Fluted optical polycarbonate headlamp lens & LED micro-optic normal (1024 -> 512)
    lu = np.linspace(0.0, 48.0, S, endpoint=False, dtype=np.float32)
    lx, ly = np.meshgrid(lu, lu)
    lens_h = 0.5 + 0.35 * np.sin(lx * math.tau) + 0.15 * np.sin(ly * math.tau * 0.5)
    emit(_height_to_normal(lens_h, strength=1.4), "stratos_lens_optic_n", "normal", (512, 512))
    led_h = 0.5 + 0.25 * np.sin(lx * math.tau) * np.sin(ly * math.tau)
    emit(_height_to_normal(led_h, strength=2.2), "stratos_led_optic_n", "normal", (512, 512))

    # 18. Baja wiper-arc glass dust gradient (keeps driver's central swept wiper zone clean!)
    gx_w = np.linspace(0.0, 1.0, 1024, dtype=np.float32)
    gy_w = np.linspace(0.0, 1.0, 512, dtype=np.float32)
    wx_g, wy_g = np.meshgrid(gx_w, gy_w)
    # Two overlapping wiper arcs centered along lower windshield edge
    arc1 = np.sqrt(((wx_g - 0.34) / 0.34) ** 2 + ((wy_g - 0.92) / 0.72) ** 2)
    arc2 = np.sqrt(((wx_g - 0.68) / 0.32) ** 2 + ((wy_g - 0.92) / 0.70) ** 2)
    swept = np.minimum(arc1, arc2)
    dust_edge = np.clip((swept - 0.86) / 0.28, 0.0, 1.0)
    grit_w = _periodic_fbm(512, [(16, 0.5), (64, 0.5)], seed=1115)
    grit_w = np.tile(grit_w, (1, 2))
    glass_dust = np.clip(dust_edge * (0.65 + 0.35 * grit_w), 0.0, 1.0)
    gw_rgb = np.stack([
        0.18 + 0.44 * glass_dust,
        0.21 + 0.36 * glass_dust,
        0.23 + 0.26 * glass_dust,
    ], axis=-1)
    emit(_to_rgb_u8(gw_rgb), "stratos_glass_wear_b", "color", (1024, 512))
    # Clear inside wiper arcs (0.11), unmistakably Mojave-dusted outside swept arcs (0.66)
    gw_o = np.clip(0.11 + 0.55 * glass_dust, 0.10, 0.68)
    emit(_to_rgb_u8(gw_o), "stratos_glass_wear_o", "data", (1024, 512))
    gw_r = np.clip(0.04 + 0.58 * glass_dust, 0.04, 0.66)
    emit(_to_rgb_u8(gw_r), "stratos_glass_wear_r", "data", (1024, 512))

    # 19. Spiderweb laminated glass fracture normal + roughness derived from generate_body.fracture()
    import generate_body as body_gen

    frac_rgba = body_gen.fracture()
    frac_alpha = np.asarray(frac_rgba.getchannel("A"), dtype=np.float32) / 255.0
    # Slight blur for crisp bevel slope along crack edges
    blur_im = frac_rgba.getchannel("A").filter(ImageFilter.GaussianBlur(radius=1.0))
    frac_h = np.asarray(blur_im, dtype=np.float32) / 255.0
    emit(_height_to_normal(frac_h, strength=8.0, wrap=False), "stratos_fracture_n", "normal", (1024, 512))
    # Crack lines are frosty rough (0.62), intact glass panes between cracks stay crisp optical (0.06)
    frac_r = np.clip(0.06 + 0.56 * np.clip((frac_alpha - 0.18) / 0.70, 0.0, 1.0), 0.06, 0.64)
    emit(_to_rgb_u8(frac_r), "stratos_fracture_r", "data", (1024, 512))

    return sorted(produced)


# ---------------------------------------------------------------------------
# BeamNG PBR v1.5 Material Library (100 materials = 50 base x 2 skins)
# ---------------------------------------------------------------------------

TEX = "/vehicles/stratos/textures/"


def _mat(
    name: str,
    stage0: dict,
    stage1: dict | None = None,
    *,
    translucent: bool = False,
    blend_op: str = "None",
    double_sided: bool = False,
    cast_shadows: bool = True,
) -> dict:
    stages = [stage0, stage1 or {}, {}, {}]
    out: dict = {
        "name": name,
        "mapTo": name,
        "class": "Material",
        "version": 1.5,
        "dynamicCubemap": True,
        "materialTag0": "beamng",
        "materialTag1": "vehicle",
        "Stages": stages,
        "translucentBlendOp": blend_op,
    }
    if stage1 is not None:
        out["activeLayers"] = 2
    if translucent:
        out["translucent"] = True
        out["translucentZWrite"] = False
    if not cast_shadows:
        out["castShadows"] = False
    if double_sided:
        out["doubleSided"] = True
    return out


def _build_skin_materials(skin: str) -> dict[str, dict]:
    """Build all 50 Stratos custom PBR v1.5 materials for `skin` ('factory' or 'baja_wear')."""
    wear = skin == "baja_wear"
    sfx = f".skin.{skin}"
    m: dict[str, dict] = {}

    def add(base: str, stage0: dict, stage1: dict | None = None, **kw) -> None:
        key = base + sfx
        m[key] = _mat(key, stage0, stage1, **kw)

    # --- 1. EXTERIOR PAINT & ACCENTS (live instanceDiffuse paintable!) ---
    if not wear:
        add(
            "stratos_paint_orange",
            {
                "baseColorFactor": [0.14, 0.14, 0.16, 1.0],
                "metallicFactor": 0.25,
                "roughnessFactor": 0.48,
            },
            {
                "colorPaletteMap": TEX + "stratos_palette_r.color.png",
                "instanceDiffuse": True,
                "metallicFactor": 1.0,
                "roughnessMap": TEX + "stratos_paint_flake_r.data.png",
                "clearCoatFactor": 1.0,
                "clearCoatMap": TEX + "stratos_paint_cc.data.png",
                "clearCoatRoughnessFactor": 0.07,
                "detailNormalMap": TEX + "stratos_orange_peel_n.normal.png",
                "detailNormalMapStrength": 0.12,
                "detailScale": [40, 40],
            },
        )
        add(
            "stratos_paint_copper",
            {
                "baseColorFactor": [0.18, 0.14, 0.12, 1.0],
                "metallicFactor": 0.4,
                "roughnessFactor": 0.42,
            },
            {
                "colorPaletteMap": TEX + "stratos_palette_g.color.png",
                "instanceDiffuse": True,
                "metallicFactor": 1.0,
                "roughnessMap": TEX + "stratos_paint_flake_r.data.png",
                "clearCoatFactor": 0.78,
                "clearCoatRoughnessFactor": 0.1,
                "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
                "detailNormalMapStrength": 0.18,
                "detailScale": [24, 24],
            },
        )
    else:
        # Baja wear: Stage 0 desert sand-blasted dust/composite substrate, Stage 1 live paint masked by stone-chips!
        add(
            "stratos_paint_orange",
            {
                "baseColorMap": TEX + "stratos_wear_dust_b.color.png",
                "normalMap": TEX + "stratos_wear_dust_n.normal.png",
                "roughnessMap": TEX + "stratos_wear_dust_r.data.png",
                "metallicFactor": 0.08,
            },
            {
                "colorPaletteMap": TEX + "stratos_palette_r.color.png",
                "instanceDiffuse": True,
                "metallicFactor": 1.0,
                "opacityMap": TEX + "stratos_wear_paint_o.data.png",
                "roughnessMap": TEX + "stratos_paint_flake_r.data.png",
                "clearCoatFactor": 0.85,
                "clearCoatMap": TEX + "stratos_wear_paint_cc.data.png",
                "clearCoatRoughnessFactor": 0.16,
                "detailNormalMap": TEX + "stratos_orange_peel_n.normal.png",
                "detailNormalMapStrength": 0.16,
                "detailScale": [40, 40],
            },
        )
        add(
            "stratos_paint_copper",
            {
                "baseColorMap": TEX + "stratos_wear_dust_b.color.png",
                "normalMap": TEX + "stratos_wear_dust_n.normal.png",
                "roughnessMap": TEX + "stratos_wear_dust_r.data.png",
                "metallicFactor": 0.12,
            },
            {
                "colorPaletteMap": TEX + "stratos_palette_g.color.png",
                "instanceDiffuse": True,
                "metallicFactor": 1.0,
                "opacityMap": TEX + "stratos_wear_paint_o.data.png",
                "clearCoatFactor": 0.55,
                "clearCoatRoughnessFactor": 0.2,
                "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
                "detailNormalMapStrength": 0.25,
                "detailScale": [24, 24],
            },
        )

    add(
        "stratos_ruby_accent",
        {
            "baseColorFactor": [0.76, 0.16, 0.12, 1.0] if not wear else [0.64, 0.20, 0.16, 1.0],
            "metallicFactor": 0.52 if not wear else 0.38,
            "roughnessFactor": 0.22 if not wear else 0.44,
            "clearCoatFactor": 0.68 if not wear else 0.28,
            "clearCoatRoughnessFactor": 0.1 if not wear else 0.22,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.25,
            "detailScale": [24, 24],
        },
    )

    # --- 2. CARBON COMPOSITE (2x2 diagonal twill weave) ---
    add(
        "stratos_carbon_composite",
        {
            "baseColorFactor": [0.58, 0.61, 0.66, 1.0] if not wear else [0.56, 0.54, 0.50, 1.0],
            "metallicFactor": 0.22 if not wear else 0.14,
            "roughnessFactor": 0.24 if not wear else 0.48,
            "clearCoatFactor": 0.80 if not wear else 0.34,
            "clearCoatRoughnessFactor": 0.11 if not wear else 0.24,
            "detailMap": TEX + "stratos_carbon_d.color.png",
            "detailNormalMap": TEX + "stratos_carbon_n.normal.png",
            "detailNormalMapStrength": 0.65,
            "roughnessDetailMap": TEX + "stratos_carbon_r.data.png",
            "ambientOcclusionDetailMap": TEX + "stratos_carbon_ao.data.png",
            "detailScale": [32, 32],
        },
    )
    add(
        "stratos_mech_carbon",
        {
            "baseColorFactor": [0.60, 0.63, 0.68, 1.0] if not wear else [0.56, 0.54, 0.50, 1.0],
            "metallicFactor": 0.22,
            "roughnessFactor": 0.28 if not wear else 0.44,
            "clearCoatFactor": 0.54 if not wear else 0.26,
            "clearCoatRoughnessFactor": 0.15 if not wear else 0.24,
            "detailMap": TEX + "stratos_carbon_d.color.png",
            "detailNormalMap": TEX + "stratos_carbon_n.normal.png",
            "detailNormalMapStrength": 0.65,
            "roughnessDetailMap": TEX + "stratos_carbon_r.data.png",
            "detailScale": [28, 28],
        },
    )
    add(
        "stratos_int_carbon_matte",
        {
            "baseColorFactor": [0.76, 0.78, 0.82, 1.0],
            "metallicFactor": 0.16,
            "roughnessFactor": 0.48,
            "clearCoatFactor": 0.14,
            "clearCoatRoughnessFactor": 0.32,
            "detailMap": TEX + "stratos_carbon_d.color.png",
            "detailNormalMap": TEX + "stratos_carbon_n.normal.png",
            "detailNormalMapStrength": 0.55,
            "roughnessDetailMap": TEX + "stratos_carbon_r.data.png",
            "detailScale": [28, 28],
        },
    )

    # --- 3. EXTERIOR TRIM, SEALS & TITANIUM ARMOR ---
    add(
        "stratos_trim_recess",
        {
            "baseColorFactor": [0.13, 0.14, 0.16, 1.0] if not wear else [0.24, 0.22, 0.20, 1.0],
            "metallicFactor": 0.08,
            "roughnessFactor": 0.68 if not wear else 0.84,
            "detailMap": TEX + "stratos_powdercoat_d.color.png",
            "detailNormalMap": TEX + "stratos_powdercoat_n.normal.png",
            "detailNormalMapStrength": 0.45,
            "roughnessDetailMap": TEX + "stratos_powdercoat_r.data.png",
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_trim_gunmetal",
        {
            "baseColorFactor": [0.40, 0.43, 0.46, 1.0] if not wear else [0.46, 0.44, 0.41, 1.0],
            "metallicFactor": 0.74 if not wear else 0.52,
            "roughnessFactor": 0.32 if not wear else 0.56,
            "detailMap": TEX + "stratos_powdercoat_d.color.png",
            "detailNormalMap": TEX + "stratos_powdercoat_n.normal.png",
            "detailNormalMapStrength": 0.42,
            "roughnessDetailMap": TEX + "stratos_powdercoat_r.data.png",
            "detailScale": [22, 22],
        },
    )
    add(
        "stratos_rubber_seal",
        {
            "baseColorFactor": [0.14, 0.15, 0.16, 1.0] if not wear else [0.26, 0.24, 0.21, 1.0],
            "metallicFactor": 0.02,
            "roughnessFactor": 0.80 if not wear else 0.90,
            "detailMap": TEX + "stratos_rubber_d.color.png",
            "detailNormalMap": TEX + "stratos_rubber_n.normal.png",
            "detailNormalMapStrength": 0.38,
            "roughnessDetailMap": TEX + "stratos_rubber_r.data.png",
            "detailScale": [28, 28],
        },
    )
    add(
        "stratos_machined_silver",
        {
            "baseColorFactor": [0.80, 0.82, 0.84, 1.0] if not wear else [0.72, 0.70, 0.67, 1.0],
            "metallicFactor": 0.90 if not wear else 0.76,
            "roughnessFactor": 0.22 if not wear else 0.40,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.35,
            "roughnessDetailMap": TEX + "stratos_brushed_r.data.png",
            "detailScale": [20, 20],
        },
    )
    add(
        "stratos_armor_titanium",
        {
            "baseColorFactor": [0.50, 0.52, 0.55, 1.0] if not wear else [0.54, 0.50, 0.45, 1.0],
            "metallicFactor": 0.78 if not wear else 0.58,
            "roughnessFactor": 0.32 if not wear else 0.54,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + ("stratos_brushed_n.normal.png" if not wear else "stratos_wear_dust_n.normal.png"),
            "detailNormalMapStrength": 0.40 if not wear else 0.55,
            "roughnessDetailMap": TEX + ("stratos_brushed_r.data.png" if not wear else "stratos_wear_dust_r.data.png"),
            "detailScale": [18, 18],
        },
    )

    # --- 4. GLAZING, OPTICS & DAY/NIGHT BALANCED EMISSIVES ---
    if not wear:
        add(
            "stratos_glass_laminated",
            {
                "baseColorFactor": [0.16, 0.22, 0.25, 0.20],
                "metallicFactor": 0.04,
                "roughnessFactor": 0.04,
                "opacityFactor": 0.20,
            },
            translucent=True,
            blend_op="LerpAlpha",
            double_sided=True,
            cast_shadows=False,
        )
        add(
            "stratos_int_clear_glass",
            {
                "baseColorFactor": [0.12, 0.16, 0.19, 0.11],
                "metallicFactor": 0.02,
                "roughnessFactor": 0.04,
                "opacityFactor": 0.11,
            },
            translucent=True,
            blend_op="LerpAlpha",
            double_sided=True,
            cast_shadows=False,
        )
    else:
        add(
            "stratos_glass_laminated",
            {
                "baseColorMap": TEX + "stratos_glass_wear_b.color.png",
                "opacityMap": TEX + "stratos_glass_wear_o.data.png",
                "roughnessMap": TEX + "stratos_glass_wear_r.data.png",
                "metallicFactor": 0.02,
                "opacityFactor": 0.85,
            },
            translucent=True,
            blend_op="LerpAlpha",
            double_sided=True,
            cast_shadows=False,
        )
        add(
            "stratos_int_clear_glass",
            {
                "baseColorMap": TEX + "stratos_glass_wear_b.color.png",
                "opacityMap": TEX + "stratos_glass_wear_o.data.png",
                "roughnessMap": TEX + "stratos_glass_wear_r.data.png",
                "metallicFactor": 0.02,
                "opacityFactor": 0.72,
            },
            translucent=True,
            blend_op="LerpAlpha",
            double_sided=True,
            cast_shadows=False,
        )

    add(
        "stratos_glass_lens",
        {
            "baseColorFactor": [0.10, 0.12, 0.15, 0.14],
            "metallicFactor": 0.02,
            "roughnessFactor": 0.04 if not wear else 0.12,
            "opacityFactor": 0.14 if not wear else 0.18,
            "detailNormalMap": TEX + "stratos_lens_optic_n.normal.png",
            "detailNormalMapStrength": 0.22,
            "detailScale": [18, 18],
        },
        translucent=True,
        blend_op="LerpAlpha",
        double_sided=True,
        cast_shadows=False,
    )
    add(
        "stratos_bp_fracture",
        {
            "baseColorFactor": [0.62, 0.74, 0.80, 1.0],
            "baseColorMap": "/vehicles/stratos/stratos_fracture.png",
            "opacityMap": "/vehicles/stratos/stratos_fracture_mask.png",
            "normalMap": TEX + "stratos_fracture_n.normal.png",
            "roughnessMap": TEX + "stratos_fracture_r.data.png",
            "metallicFactor": 0.02,
            "opacityFactor": 0.46,
        },
        translucent=True,
        blend_op="LerpAlpha",
        double_sided=True,
        cast_shadows=False,
    )

    add(
        "stratos_led_white",
        {
            "baseColorFactor": [0.96, 0.98, 1.0, 1.0],
            "metallicFactor": 0.08,
            "roughnessFactor": 0.12,
            "emissiveFactor": [1.85, 2.0, 2.2],
            "emissiveIntensityNits": 4200,
            "detailNormalMap": TEX + "stratos_led_optic_n.normal.png",
            "detailNormalMapStrength": 0.35,
            "detailScale": [20, 20],
        },
    )
    add(
        "stratos_led_red",
        {
            "baseColorFactor": [0.96, 0.14, 0.08, 1.0],
            "metallicFactor": 0.1,
            "roughnessFactor": 0.14,
            "emissiveFactor": [2.0, 0.03, 0.008],
            "emissiveIntensityNits": 2400,
            "detailNormalMap": TEX + "stratos_led_optic_n.normal.png",
            "detailNormalMapStrength": 0.35,
            "detailScale": [20, 20],
        },
    )
    add(
        "stratos_led_amber",
        {
            "baseColorFactor": [1.0, 0.52, 0.08, 1.0],
            "metallicFactor": 0.08,
            "roughnessFactor": 0.16,
            "emissiveFactor": [1.8, 0.34, 0.01],
            "emissiveIntensityNits": 1800,
            "detailNormalMap": TEX + "stratos_led_optic_n.normal.png",
            "detailNormalMapStrength": 0.35,
            "detailScale": [20, 20],
        },
    )

    # --- 5. MECHANICAL & UNDERCARRIAGE (17 remaining; mech_carbon above) ---
    add(
        "stratos_mech_frame_coat",
        {
            "baseColorFactor": [0.32, 0.34, 0.36, 1.0] if not wear else [0.42, 0.38, 0.33, 1.0],
            "metallicFactor": 0.56 if not wear else 0.34,
            "roughnessFactor": 0.40 if not wear else 0.68,
            "detailMap": TEX + "stratos_powdercoat_d.color.png",
            "detailNormalMap": TEX + "stratos_powdercoat_n.normal.png",
            "detailNormalMapStrength": 0.50,
            "roughnessDetailMap": TEX + "stratos_powdercoat_r.data.png",
            "detailScale": [40, 40],
        },
    )
    add(
        "stratos_mech_cast_alu",
        {
            "baseColorFactor": [0.70, 0.72, 0.74, 1.0] if not wear else [0.60, 0.57, 0.52, 1.0],
            "metallicFactor": 0.84 if not wear else 0.66,
            "roughnessFactor": 0.42 if not wear else 0.58,
            "detailMap": TEX + "stratos_cast_d.color.png",
            "detailNormalMap": TEX + "stratos_cast_n.normal.png",
            "detailNormalMapStrength": 0.55,
            "roughnessDetailMap": TEX + "stratos_cast_r.data.png",
            "ambientOcclusionDetailMap": TEX + "stratos_cast_ao.data.png",
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_mech_billet_alu",
        {
            "baseColorFactor": [0.87, 0.89, 0.91, 1.0] if not wear else [0.74, 0.71, 0.66, 1.0],
            "metallicFactor": 0.94 if not wear else 0.78,
            "roughnessFactor": 0.20 if not wear else 0.38,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.38,
            "roughnessDetailMap": TEX + "stratos_brushed_r.data.png",
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_mech_chrome",
        {
            "baseColorFactor": [0.95, 0.96, 0.97, 1.0],
            "metallicFactor": 0.98,
            "roughnessFactor": 0.06 if not wear else 0.10,
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.06,
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_mech_anodized_orange",
        {
            "baseColorFactor": [0.91, 0.40, 0.11, 1.0] if not wear else [0.78, 0.39, 0.16, 1.0],
            "metallicFactor": 0.74 if not wear else 0.56,
            "roughnessFactor": 0.22 if not wear else 0.40,
            "clearCoatFactor": 0.64 if not wear else 0.30,
            "clearCoatRoughnessFactor": 0.10 if not wear else 0.22,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.28,
            "detailScale": [20, 20],
        },
    )
    add(
        "stratos_mech_anodized_red",
        {
            "baseColorFactor": [0.84, 0.19, 0.16, 1.0] if not wear else [0.72, 0.22, 0.19, 1.0],
            "metallicFactor": 0.76 if not wear else 0.58,
            "roughnessFactor": 0.22 if not wear else 0.38,
            "clearCoatFactor": 0.55 if not wear else 0.25,
            "clearCoatRoughnessFactor": 0.12 if not wear else 0.24,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.28,
            "detailScale": [20, 20],
        },
    )
    add(
        "stratos_mech_anodized_black",
        {
            "baseColorFactor": [0.22, 0.24, 0.26, 1.0] if not wear else [0.30, 0.29, 0.27, 1.0],
            "metallicFactor": 0.78 if not wear else 0.58,
            "roughnessFactor": 0.28 if not wear else 0.48,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.30,
            "detailScale": [22, 22],
        },
    )
    add(
        "stratos_mech_steel_dark",
        {
            "baseColorFactor": [0.48, 0.50, 0.53, 1.0] if not wear else [0.46, 0.44, 0.40, 1.0],
            "metallicFactor": 0.86 if not wear else 0.68,
            "roughnessFactor": 0.36 if not wear else 0.54,
            "detailMap": TEX + "stratos_cast_d.color.png",
            "detailNormalMap": TEX + "stratos_cast_n.normal.png",
            "detailNormalMapStrength": 0.45,
            "roughnessDetailMap": TEX + "stratos_cast_r.data.png",
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_mech_rotor_iron",
        {
            "baseColorFactor": [0.72, 0.74, 0.76, 1.0] if not wear else [0.58, 0.56, 0.54, 1.0],
            "metallicFactor": 0.90 if not wear else 0.82,
            "roughnessFactor": 0.28 if not wear else 0.38,
            "detailMap": TEX + "stratos_rotor_d.color.png",
            "detailNormalMap": TEX + "stratos_rotor_n.normal.png",
            "detailNormalMapStrength": 0.55,
            "roughnessDetailMap": TEX + "stratos_rotor_r.data.png",
            "detailScale": [12, 12],
        },
    )
    add(
        "stratos_mech_exhaust_ti",
        {
            "baseColorMap": TEX + ("stratos_exhaust_ti_b.color.png" if not wear else "stratos_exhaust_ti_wear_b.color.png"),
            "metallicFactor": 0.92,
            "roughnessFactor": 0.26 if not wear else 0.34,
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.32,
            "detailScale": [16, 16],
        },
    )
    add(
        "stratos_mech_heat_wrap",
        {
            "baseColorFactor": [0.64, 0.60, 0.53, 1.0] if not wear else [0.52, 0.46, 0.39, 1.0],
            "metallicFactor": 0.08,
            "roughnessFactor": 0.82,
            "detailMap": TEX + "stratos_heatwrap_d.color.png",
            "detailNormalMap": TEX + "stratos_heatwrap_n.normal.png",
            "detailNormalMapStrength": 0.65,
            "roughnessDetailMap": TEX + "stratos_heatwrap_r.data.png",
            "detailScale": [24, 24],
        },
    )
    if not wear:
        add(
            "stratos_mech_rubber",
            {
                "baseColorFactor": [0.11, 0.115, 0.12, 1.0],
                "metallicFactor": 0.02,
                "roughnessFactor": 0.85,
                "detailMap": TEX + "stratos_rubber_d.color.png",
                "detailNormalMap": TEX + "stratos_rubber_n.normal.png",
                "detailNormalMapStrength": 0.55,
                "roughnessDetailMap": TEX + "stratos_rubber_r.data.png",
                "detailScale": [36, 36],
            },
        )
    else:
        add(
            "stratos_mech_rubber",
            {
                "baseColorMap": TEX + "stratos_rubber_wear_b.color.png",
                "roughnessMap": TEX + "stratos_rubber_wear_r.data.png",
                "metallicFactor": 0.01,
                "detailNormalMap": TEX + "stratos_rubber_n.normal.png",
                "detailNormalMapStrength": 0.60,
                "detailScale": [36, 36],
            },
        )
    add(
        "stratos_mech_silicone_blue",
        {
            "baseColorFactor": [0.18, 0.42, 0.72, 1.0] if not wear else [0.28, 0.44, 0.62, 1.0],
            "metallicFactor": 0.05,
            "roughnessFactor": 0.34 if not wear else 0.50,
            "detailNormalMap": TEX + "stratos_rubber_n.normal.png",
            "detailNormalMapStrength": 0.16,
            "detailScale": [18, 18],
        },
    )
    add(
        "stratos_mech_braided_line",
        {
            "baseColorFactor": [0.75, 0.77, 0.79, 1.0],
            "metallicFactor": 0.88,
            "roughnessFactor": 0.36,
            "detailMap": TEX + "stratos_braided_d.color.png",
            "detailNormalMap": TEX + "stratos_braided_n.normal.png",
            "detailNormalMapStrength": 0.70,
            "roughnessDetailMap": TEX + "stratos_braided_r.data.png",
            "detailScale": [28, 28],
        },
    )
    add(
        "stratos_mech_webbing",
        {
            "baseColorFactor": [0.30, 0.32, 0.36, 1.0] if not wear else [0.42, 0.39, 0.35, 1.0],
            "metallicFactor": 0.02,
            "roughnessFactor": 0.86,
            "detailMap": TEX + "stratos_webbing_d.color.png",
            "detailNormalMap": TEX + "stratos_webbing_n.normal.png",
            "detailNormalMapStrength": 0.55,
            "roughnessDetailMap": TEX + "stratos_webbing_r.data.png",
            "detailScale": [18, 18],
        },
    )
    add(
        "stratos_mech_fastener_zinc",
        {
            "baseColorFactor": [0.89, 0.86, 0.75, 1.0],
            "metallicFactor": 0.92,
            "roughnessFactor": 0.24,
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.20,
            "detailScale": [16, 16],
        },
    )
    add(
        "stratos_mech_radiator_core",
        {
            "baseColorFactor": [0.46, 0.49, 0.52, 1.0] if not wear else [0.50, 0.47, 0.43, 1.0],
            "metallicFactor": 0.78 if not wear else 0.60,
            "roughnessFactor": 0.44 if not wear else 0.62,
            "detailMap": TEX + "stratos_radiator_d.color.png",
            "detailNormalMap": TEX + "stratos_radiator_n.normal.png",
            "detailNormalMapStrength": 0.75,
            "roughnessDetailMap": TEX + "stratos_radiator_r.data.png",
            "ambientOcclusionDetailMap": TEX + "stratos_radiator_ao.data.png",
            "detailScale": [22, 22],
        },
    )

    # --- 6. INTERIOR COCKPIT & ANTI-GLARE SURFACES (14 remaining) ---
    add(
        "stratos_int_alcantara_dark",
        {
            "baseColorFactor": [0.145, 0.150, 0.162, 1.0] if not wear else [0.20, 0.19, 0.18, 1.0],
            "metallicFactor": 0.01,
            "roughnessFactor": 0.93,
            "detailMap": TEX + "stratos_alcantara_d.color.png",
            "detailNormalMap": TEX + "stratos_alcantara_n.normal.png",
            "detailNormalMapStrength": 0.45,
            "roughnessDetailMap": TEX + "stratos_alcantara_r.data.png",
            "detailScale": [28, 28],
        },
    )
    add(
        "stratos_int_alcantara_perf",
        {
            "baseColorFactor": [0.21, 0.22, 0.24, 1.0] if not wear else [0.26, 0.25, 0.23, 1.0],
            "metallicFactor": 0.01,
            "roughnessFactor": 0.91,
            "detailMap": TEX + "stratos_alcantara_perf_d.color.png",
            "detailNormalMap": TEX + "stratos_alcantara_perf_n.normal.png",
            "detailNormalMapStrength": 0.60,
            "ambientOcclusionDetailMap": TEX + "stratos_alcantara_perf_ao.data.png",
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_int_soft_polymer",
        {
            "baseColorFactor": [0.22, 0.23, 0.25, 1.0] if not wear else [0.28, 0.27, 0.25, 1.0],
            "metallicFactor": 0.03,
            "roughnessFactor": 0.72,
            "detailMap": TEX + "stratos_alcantara_d.color.png",
            "detailNormalMap": TEX + "stratos_alcantara_n.normal.png",
            "detailNormalMapStrength": 0.24,
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_int_billet_gunmetal",
        {
            "baseColorFactor": [0.46, 0.48, 0.51, 1.0],
            "metallicFactor": 0.78,
            "roughnessFactor": 0.44,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.32,
            "detailScale": [20, 20],
        },
    )
    add(
        "stratos_int_billet_silver",
        {
            "baseColorFactor": [0.76, 0.78, 0.80, 1.0],
            "metallicFactor": 0.84,
            "roughnessFactor": 0.38,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.35,
            "detailScale": [20, 20],
        },
    )
    # Daytime steering-wheel TDC & bezel anti-glare satin bead-blasted anodized orange
    add(
        "stratos_int_anodized_orange",
        {
            "baseColorFactor": [0.88, 0.39, 0.12, 1.0],
            "metallicFactor": 0.58,
            "roughnessFactor": 0.42,
            "clearCoatFactor": 0.12,
            "clearCoatRoughnessFactor": 0.34,
            "detailMap": TEX + "stratos_brushed_d.color.png",
            "detailNormalMap": TEX + "stratos_brushed_n.normal.png",
            "detailNormalMapStrength": 0.28,
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_int_harness_red",
        {
            "baseColorFactor": [0.78, 0.17, 0.15, 1.0] if not wear else [0.68, 0.20, 0.18, 1.0],
            "metallicFactor": 0.02,
            "roughnessFactor": 0.82,
            "detailMap": TEX + "stratos_webbing_d.color.png",
            "detailNormalMap": TEX + "stratos_webbing_n.normal.png",
            "detailNormalMapStrength": 0.60,
            "roughnessDetailMap": TEX + "stratos_webbing_r.data.png",
            "detailScale": [22, 22],
        },
    )
    add(
        "stratos_int_stitch_orange",
        {
            "baseColorFactor": [0.94, 0.50, 0.14, 1.0],
            "metallicFactor": 0.03,
            "roughnessFactor": 0.76,
            "detailNormalMap": TEX + "stratos_webbing_n.normal.png",
            "detailNormalMapStrength": 0.40,
            "detailScale": [32, 32],
        },
    )
    add(
        "stratos_int_cage_foam",
        {
            "baseColorFactor": [0.20, 0.21, 0.22, 1.0],
            "metallicFactor": 0.0,
            "roughnessFactor": 0.94,
            "detailNormalMap": TEX + "stratos_rubber_n.normal.png",
            "detailNormalMapStrength": 0.45,
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_int_floor_grip",
        {
            "baseColorFactor": [0.40, 0.42, 0.45, 1.0] if not wear else [0.48, 0.45, 0.40, 1.0],
            "metallicFactor": 0.68 if not wear else 0.46,
            "roughnessFactor": 0.46 if not wear else 0.68,
            "detailMap": TEX + "stratos_diamond_d.color.png",
            "detailNormalMap": TEX + "stratos_diamond_n.normal.png",
            "detailNormalMapStrength": 0.75,
            "roughnessDetailMap": TEX + "stratos_diamond_r.data.png",
            "ambientOcclusionDetailMap": TEX + "stratos_diamond_ao.data.png",
            "detailScale": [18, 18],
        },
    )
    add(
        "stratos_int_fire_red",
        {
            "baseColorFactor": [0.84, 0.16, 0.13, 1.0],
            "metallicFactor": 0.45,
            "roughnessFactor": 0.18,
            "clearCoatFactor": 0.85,
            "clearCoatRoughnessFactor": 0.08,
            "detailNormalMap": TEX + "stratos_orange_peel_n.normal.png",
            "detailNormalMapStrength": 0.12,
            "detailScale": [24, 24],
        },
    )
    add(
        "stratos_int_screen_cluster",
        {
            "baseColorFactor": [0.15, 0.34, 0.42, 1.0],
            "metallicFactor": 0.06,
            "roughnessFactor": 0.24,
            "emissiveFactor": [0.14, 0.52, 0.72],
            "emissiveIntensityNits": 220,
        },
    )
    add(
        "stratos_int_screen_gps",
        {
            "baseColorFactor": [0.36, 0.31, 0.18, 1.0],
            "metallicFactor": 0.06,
            "roughnessFactor": 0.24,
            "emissiveFactor": [0.62, 0.40, 0.10],
            "emissiveIntensityNits": 200,
        },
    )
    add(
        "stratos_int_dial_face",
        {
            "baseColorFactor": [0.16, 0.18, 0.20, 1.0],
            "metallicFactor": 0.10,
            "roughnessFactor": 0.32,
            "emissiveFactor": [0.05, 0.07, 0.09],
            "emissiveIntensityNits": 80,
        },
    )
    add(
        "stratos_int_graphics",
        {
            "baseColorFactor": [1.0, 1.0, 1.0, 1.0],
            "metallicFactor": 0.0,
            "roughnessFactor": 0.34,
            "emissiveFactor": [0.54, 0.56, 0.58],
            "emissiveIntensityNits": 240,
            "baseColorMap": "/vehicles/stratos/stratos_instruments.png",
            "emissiveMap": "/vehicles/stratos/stratos_instruments.png",
        },
    )
    return m


def build_phase11_mod_files() -> dict[str, dict]:
    spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))
    base_pc = json.loads((MOD_DIR / "body_physics.pc").read_text(encoding="utf-8"))
    base_info = json.loads((MOD_DIR / "info_body_physics.json").read_text(encoding="utf-8"))

    pbr_mats: dict[str, dict] = {}
    pbr_mats.update(_build_skin_materials("factory"))
    pbr_mats.update(_build_skin_materials("baja_wear"))

    mat_jbeam = {
        "stratos_pbr_materials": {
            "information": {
                "authors": "Project Stratos",
                "name": "Production PBR v1.5 Material Suite",
                "value": 2500,
            },
            "slotType": "stratos_mod",
            "slots2": [
                ["name", "allowTypes", "denyTypes", "default", "description"],
                ["paint_design", ["paint_design"], [], "stratos_skin_factory", "Paint & Surface Finish"],
            ],
        },
        "stratos_skin_factory": {
            "information": {
                "authors": "Project Stratos",
                "name": "Factory PBR Metallic & Carbon",
                "value": 1200,
            },
            "slotType": "paint_design",
            "globalSkin": "factory",
        },
        "stratos_skin_baja_wear": {
            "information": {
                "authors": "Project Stratos",
                "name": "Baja Desert Weathered & Patina",
                "value": 1600,
            },
            "slotType": "paint_design",
            "globalSkin": "baja_wear",
        },
    }

    paints_spec = spec["paints"]
    default_paints = [
        paints_spec["Stratos Ember Orange"],
        paints_spec["Stratos Copper Accent"],
        paints_spec["Basalt Satin"],
    ]

    pc_factory = json.loads(json.dumps(base_pc))
    pc_factory["parts"]["stratos_mod"] = "stratos_pbr_materials"
    pc_factory["parts"]["paint_design"] = "stratos_skin_factory"
    pc_factory["paints"] = default_paints

    info_factory = dict(base_info)
    info_factory["Configuration"] = "Prerunner | Factory PBR"
    info_factory["Description"] = (
        "Full deformable two-seat Stratos Prerunner with production PBR v1.5 materials: live paintable "
        "metallic clearcoat, 2x2 twill carbon, CNC billet, anti-glare Alcantara, and calibrated day/night optics."
    )

    pc_wear = json.loads(json.dumps(base_pc))
    pc_wear["parts"]["stratos_mod"] = "stratos_pbr_materials"
    pc_wear["parts"]["paint_design"] = "stratos_skin_baja_wear"
    pc_wear["paints"] = default_paints

    info_wear = dict(base_info)
    info_wear["Configuration"] = "Prerunner | Baja Weathered"
    info_wear["Description"] = (
        "Baja desert-weathered Stratos Prerunner PBR finish: live paint over sand-blasted stone chips, "
        "dusty 39-inch tires and frame, heat-cycled titanium exhaust, and wiper-arc windshield dust."
    )

    return {
        "pbr.materials.json": pbr_mats,
        "stratos_materials.jbeam": mat_jbeam,
        "materials_factory.pc": pc_factory,
        "info_materials_factory.json": info_factory,
        "materials_wear.pc": pc_wear,
        "info_materials_wear.json": info_wear,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Phase 11 PBR textures, materials, skins, and configs.")
    parser.add_argument("--deploy", action="store_true", help="Copy Phase 11 assets to BeamNG unpacked mod folder.")
    parser.add_argument("--skip-textures", action="store_true", help="Only regenerate JSON/JBeam/PC mod files.")
    args = parser.parse_args()

    tex_files: list[str] = []
    if not args.skip_textures:
        tex_files = generate_all_textures()
        print(f"Generated {len(tex_files)} PBR textures in textures/source, textures/production, and mod/vehicles/stratos/textures")

    mod_files = build_phase11_mod_files()
    for fname, obj in mod_files.items():
        nl = "\r\n" if fname.endswith(".json") else "\n"
        (MOD_DIR / fname).write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8", newline=nl)
    print(f"Wrote {len(mod_files)} Phase 11 mod files ({len(mod_files['pbr.materials.json'])} PBR materials)")

    if args.deploy:
        assert DEPLOY_DIR.is_dir(), f"BeamNG unpacked stratos deploy folder missing: {DEPLOY_DIR}"
        deploy_tex = DEPLOY_DIR / "textures"
        deploy_tex.mkdir(parents=True, exist_ok=True)
        for p in sorted(MOD_TEX_DIR.glob("*.png")):
            shutil.copyfile(p, deploy_tex / p.name)
        for fname in mod_files:
            shutil.copyfile(MOD_DIR / fname, DEPLOY_DIR / fname)
        print(f"Deployed {len(list(MOD_TEX_DIR.glob('*.png')))} textures and {len(mod_files)} mod files to {DEPLOY_DIR}")


if __name__ == "__main__":
    main()
