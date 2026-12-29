"""Audit UV texel density, bounds, non-collapsed triangles, and effective PBR detail density across all active DAEs."""
from __future__ import annotations

import json
import math
import statistics
import xml.etree.ElementTree as ET
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
MOD_DIR = ROOT / "mod" / "vehicles" / "stratos"
SPEC_PATH = ROOT / "engineering" / "materials" / "materials_spec.json"
OUT_PATH = ROOT / "tests" / "validation" / "materials_uv.json"
NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}

ACTIVE_DAES = [
    "stratos_exterior.dae",
    "stratos_mechanical.dae",
    "stratos_interior.dae",
    "stratos_body.dae",
]


def _normalize_mat_name(raw: str) -> str:
    return raw[:-9] if raw.endswith("-material") else raw


def _detail_scale_lookup() -> dict[str, tuple[float, int]]:
    """Return {base_material_name: (detail_scale_geom_mean, actual_detail_tex_px)} from pbr.materials.json."""
    pbr_path = MOD_DIR / "pbr.materials.json"
    if not pbr_path.exists():
        return {}
    pbr = json.loads(pbr_path.read_text(encoding="utf-8"))
    tex_px_cache: dict[str, int] = {}

    def tex_width(rel_path: str | None, default_px: int) -> int:
        if not rel_path or not rel_path.startswith("/vehicles/stratos/"):
            return default_px
        if rel_path not in tex_px_cache:
            fp = MOD_DIR / rel_path[len("/vehicles/stratos/") :]
            if fp.exists():
                with Image.open(fp) as im:
                    tex_px_cache[rel_path] = int(im.width)
            else:
                tex_px_cache[rel_path] = default_px
        return tex_px_cache[rel_path]

    out: dict[str, tuple[float, int]] = {}
    for key, mat in pbr.items():
        if not key.endswith(".skin.factory"):
            continue
        base = key[: -len(".skin.factory")]
        st0 = mat.get("Stages", [{}])[0] or {}
        st1 = mat.get("Stages", [{}, {}])[1] or {}
        scale = st0.get("detailScale") or st1.get("detailScale")
        if isinstance(scale, list) and len(scale) == 2:
            s_val = math.sqrt(float(scale[0]) * float(scale[1]))
            d_ref = (
                st0.get("detailMap")
                or st0.get("detailNormalMap")
                or st1.get("detailNormalMap")
                or st0.get("roughnessDetailMap")
            )
            out[base] = (s_val, tex_width(d_ref, 512))
        else:
            b_ref = st0.get("baseColorMap") or st0.get("normalMap")
            out[base] = (1.0, tex_width(b_ref, 1024))
    return out


def compute_uv_report() -> dict:
    detail_lookup = _detail_scale_lookup()
    dae_reports: dict[str, dict] = {}
    all_meshes: list[dict] = []
    mat_totals: dict[str, list[float]] = {}  # mat -> [area_3d, area_uv, tri_count]
    missing_uv = 0
    oob_uv_meshes = 0
    collapsed_tris = 0
    total_tris = 0

    for df in ACTIVE_DAES:
        root = ET.parse(MOD_DIR / df).getroot()
        meshes: list[dict] = []
        for geom in root.findall(".//c:library_geometries/c:geometry", NS):
            gid = geom.attrib["id"]
            name = geom.attrib.get("name", gid)
            pos_el = geom.find(f".//c:source[@id='{gid}-positions']/c:float_array", NS)
            uv_el = geom.find(f".//c:source[@id='{gid}-map-0']/c:float_array", NS)
            if pos_el is None or uv_el is None or not uv_el.text:
                missing_uv += 1
                continue
            pos = list(map(float, pos_el.text.split()))
            uv = list(map(float, uv_el.text.split()))
            if not all(-1e-4 <= x <= 1.0001 for x in uv):
                oob_uv_meshes += 1

            mesh_3d = 0.0
            mesh_uv = 0.0
            mesh_tris = 0
            mesh_collapsed = 0
            mesh_mats: dict[str, list[float]] = {}
            for tri in geom.findall("c:mesh/c:triangles", NS):
                mat = _normalize_mat_name(tri.attrib.get("material", "NONE"))
                idx = list(map(int, tri.findtext("c:p", namespaces=NS).split()))
                inputs = tri.findall("c:input", NS)
                stride = max(int(inp.attrib["offset"]) for inp in inputs) + 1
                v_off = next(int(inp.attrib["offset"]) for inp in inputs if inp.attrib["semantic"] == "VERTEX")
                t_off = next(int(inp.attrib["offset"]) for inp in inputs if inp.attrib["semantic"] == "TEXCOORD")
                m_3d = 0.0
                m_uv = 0.0
                m_tris = 0
                for i in range(0, len(idx), stride * 3):
                    va, vb, vc = [3 * idx[i + k * stride + v_off] for k in range(3)]
                    ta, tb, tc = [2 * idx[i + k * stride + t_off] for k in range(3)]
                    ux, uy, uz = pos[vb] - pos[va], pos[vb + 1] - pos[va + 1], pos[vb + 2] - pos[va + 2]
                    vx, vy, vz = pos[vc] - pos[va], pos[vc + 1] - pos[va + 1], pos[vc + 2] - pos[va + 2]
                    cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
                    a3 = 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)
                    area2 = (uv[tb] - uv[ta]) * (uv[tc + 1] - uv[ta + 1]) - (uv[tc] - uv[ta]) * (uv[tb + 1] - uv[ta + 1])
                    if abs(area2) < 1e-14:
                        collapsed_tris += 1
                        mesh_collapsed += 1
                    auv = 0.5 * abs(area2)
                    m_3d += a3
                    m_uv += auv
                    m_tris += 1
                mesh_3d += m_3d
                mesh_uv += m_uv
                mesh_tris += m_tris
                total_tris += m_tris
                mm = mesh_mats.setdefault(mat, [0.0, 0.0, 0])
                mm[0] += m_3d
                mm[1] += m_uv
                mm[2] += m_tris
                mt = mat_totals.setdefault(mat, [0.0, 0.0, 0])
                mt[0] += m_3d
                mt[1] += m_uv
                mt[2] += m_tris

            base_td_1024 = 1024.0 * math.sqrt(mesh_uv / mesh_3d) if mesh_3d > 0 else 0.0
            # Weighted effective detail texel density across mesh's materials
            eff_num = 0.0
            for mat, (a3, auv, _) in mesh_mats.items():
                scale_val, tex_px = detail_lookup.get(mat, (1.0, 1024))
                td_m = tex_px * scale_val * math.sqrt(auv / a3) if a3 > 0 else 0.0
                eff_num += td_m * a3
            eff_td = eff_num / mesh_3d if mesh_3d > 0 else base_td_1024

            rec = {
                "dae": df,
                "mesh": name,
                "triangles": mesh_tris,
                "collapsed_uv_triangles": mesh_collapsed,
                "surface_area_m2": round(mesh_3d, 4),
                "uv_area": round(mesh_uv, 4),
                "base_td_1024_px_per_m": round(base_td_1024, 2),
                "effective_detail_px_per_m": round(eff_td, 2),
                "materials": sorted(mesh_mats.keys()),
            }
            meshes.append(rec)
            all_meshes.append(rec)

        tds = sorted(m["base_td_1024_px_per_m"] for m in meshes)
        effs = sorted(m["effective_detail_px_per_m"] for m in meshes)
        dae_reports[df] = {
            "mesh_count": len(meshes),
            "triangles": sum(m["triangles"] for m in meshes),
            "collapsed_uv_triangles": sum(m["collapsed_uv_triangles"] for m in meshes),
            "base_td_1024_min_px_per_m": round(tds[0], 2),
            "base_td_1024_median_px_per_m": round(statistics.median(tds), 2),
            "base_td_1024_max_px_per_m": round(tds[-1], 2),
            "effective_detail_min_px_per_m": round(effs[0], 2),
            "effective_detail_median_px_per_m": round(statistics.median(effs), 2),
            "lowest_base_meshes": sorted(meshes, key=lambda x: x["base_td_1024_px_per_m"])[:5],
        }

    # Check bilateral L/R UV density symmetry: separate Phase 07-09 primary pairs vs Phase 10 split trim strips
    by_name = {m["mesh"]: m for m in all_meshes}
    primary_lr_max_pct = 0.0
    primary_lr_pairs = 0
    body_split_lr_details: dict[str, float] = {}
    for name, rec in sorted(by_name.items()):
        for suf_l, suf_r in (("_L", "_R"), ("_FL", "_FR"), ("_RL", "_RR")):
            if name.endswith(suf_l):
                partner = name[: -len(suf_l)] + suf_r
                if partner in by_name:
                    a = rec["base_td_1024_px_per_m"]
                    b = by_name[partner]["base_td_1024_px_per_m"]
                    asym = 100.0 * abs(a - b) / max(0.5 * (a + b), 1e-6)
                    if rec["dae"] == "stratos_body.dae" and ("seal" in name or "belt" in name):
                        body_split_lr_details[f"{name}/{partner}"] = round(asym, 3)
                    else:
                        primary_lr_max_pct = max(primary_lr_max_pct, asym)
                        primary_lr_pairs += 1

    per_material = {}
    for mat, (a3, auv, tcnt) in sorted(mat_totals.items()):
        base_td = 1024.0 * math.sqrt(auv / a3) if a3 > 0 else 0.0
        scale_val, tex_px = detail_lookup.get(mat, (1.0, 1024))
        eff_td = tex_px * scale_val * math.sqrt(auv / a3) if a3 > 0 else 0.0
        per_material[mat] = {
            "triangles": int(tcnt),
            "surface_area_m2": round(a3, 4),
            "uv_area": round(auv, 4),
            "base_td_1024_px_per_m": round(base_td, 2),
            "detail_scale": round(scale_val, 2),
            "effective_detail_px_per_m": round(eff_td, 2),
        }

    return {
        "total_meshes": len(all_meshes),
        "total_triangles": total_tris,
        "missing_uv_meshes": missing_uv,
        "oob_uv_meshes": oob_uv_meshes,
        "collapsed_uv_triangles": collapsed_tris,
        "primary_bilateral_lr_pairs_checked": primary_lr_pairs,
        "primary_bilateral_lr_max_asymmetry_pct": round(primary_lr_max_pct, 3),
        "body_split_trim_lr_asymmetry_pct": body_split_lr_details,
        "overall_effective_detail_min_px_per_m": round(min(m["effective_detail_px_per_m"] for m in all_meshes), 2),
        "overall_effective_detail_median_px_per_m": round(
            statistics.median(m["effective_detail_px_per_m"] for m in all_meshes), 2
        ),
        "per_dae": dae_reports,
        "per_material": per_material,
    }


def main() -> None:
    rep = compute_uv_report()
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8", newline="\r\n")
    print(
        f"Wrote {OUT_PATH.relative_to(ROOT)} | {rep['total_meshes']} meshes / {rep['total_triangles']} tris | "
        f"missing_uv={rep['missing_uv_meshes']} oob={rep['oob_uv_meshes']} collapsed={rep['collapsed_uv_triangles']} | "
        f"primary LR asym={rep['primary_bilateral_lr_max_asymmetry_pct']}% ({rep['primary_bilateral_lr_pairs_checked']} pairs) | "
        f"min eff detail={rep['overall_effective_detail_min_px_per_m']} px/m"
    )


if __name__ == "__main__":
    main()
