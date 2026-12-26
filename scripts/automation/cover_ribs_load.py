"""Coupled 16-bolt ribbed-cover and inward lower-corner gusset solver."""
import sys, json
from pathlib import Path
from functools import lru_cache
from itertools import product
_SOLVER = str(Path(__file__).resolve().parents[2] / 'builds/solver')
if _SOLVER not in sys.path and Path(_SOLVER).is_dir():
    sys.path.insert(0, _SOLVER)
from scipy.sparse import (coo_matrix, csr_matrix, block_diag, bmat,
                          diags, kron, vstack, hstack, eye)
from scipy.sparse.linalg import splu
from scipy.linalg import block_diag as dense_bd
from cover_ribs_layout import (ROOT, WORK, CR_CFG, RIB_W, RIB_H, B_EFF, B_NARROW,
                               GUSSET_T, GUSSET_DEP, GUSSET_X_FULL, GUSSET_X_END,
                               GUSSET_Z_FULL, GUSSET_Z_END, FILM_H, FILM_BREAK,
                               Z_LO, rib_segments, np)
from end_clamp_layout import (E_CFG, C_CFG, F, DEP, PITCH, HEIGHT, X, Y, Z,
                              COUNT, Z_HI, STATIONS_Z, IDLER_SPAN, IDLER_STATIONS,
                              OUTPUT_VOID_Z)
from end_clamp_load import (VOID_MODES, WAVE_CORNERS, rail_beam, flexible_end,
                            pitch_compression, wave_field, draw_patterns)
from return_layout import CENTER, A as RET_A, B as RET_B, LEFT as RET_L, RIGHT as RET_R, DROP as RET_DROP
from return_load import strip as ext_strip
from collar_load import (discretize, section, joint, annulus, support_flex, arm_flex,
                         reactions, solve_contact, TIES, P, R, S, E, J,
                         WIDTH, ARM, EDGES, OFF, KB, GRIP, load, sha)
from collar_window import THREAD
from housing import plate as orig_plate, NU, T, DEPTH

LOAD_FILES = [
    'engineering/powertrain/cover_ribs.json', 'engineering/powertrain/end_clamp.json',
    'engineering/powertrain/return.json', 'engineering/powertrain/saddle.json',
    'engineering/powertrain/joints.json', 'engineering/powertrain/collar.json',
    'engineering/powertrain/flange.json', 'engineering/powertrain/transfer.json',
    'engineering/hardpoints.json', 'engineering/vehicle_spec.json',
    'tests/validation/collar_seats.json', 'tests/validation/flange_load.json',
    'tests/validation/end_clamp_seats.json',
]
LOAD_FILES += ['scripts/automation/' + k + '.py' for k in (
    'cover_ribs_layout', 'cover_ribs_load', 'end_clamp_layout', 'end_clamp_load',
    'return_layout', 'return_load', 'collar_load', 'collar_spatial', 'collar_window',
    'flange_layout', 'flange_load', 'saddle', 'saddle_layout', 'joints', 'bond',
    'housing', 'support', 'transfer', 'section', 'linkage')]


def rib_section(b_r=RIB_W, h_r=RIB_H, b_eff=B_EFF, composite=True):
    """Return added rib (EI, GJ, kGA) above the bare 6 mm MITC4 cover plate.
    When composite=True, computes the exact parallel-axis T-beam neutral-axis shift
    with effective plate flange width b_eff and subtracts bare plate inertia b_eff*T^3/12.
    When composite=False, uses only the uncoupled rectangular rib inertia b_r*h_r^3/12.
    """
    assert b_r > 0 and h_r > 0 and b_eff >= 0
    if composite and b_eff > 0:
        a_p = b_eff * T
        a_r = b_r * h_r
        ecc = (T + h_r) / 2.0
        y_bar = (a_r * ecc) / (a_p + a_r)
        i_p0 = b_eff * T**3 / 12.0
        i_comp = i_p0 + a_p * y_bar**2 + b_r * h_r**3 / 12.0 + a_r * (ecc - y_bar)**2
        d_i = i_comp - i_p0
    else:
        d_i = b_r * h_r**3 / 12.0
    g_mod = E / (2.0 * (1.0 + NU))
    a_s, b_s = max(b_r, h_r), min(b_r, h_r)
    j_t = a_s * b_s**3 * (1.0 / 3.0 - 0.21 * (b_s / a_s) * (1.0 - (b_s / a_s)**4 / 12.0))
    return E * d_i, g_mod * j_t, (5.0 / 6.0) * g_mod * b_r * h_r


def rib_stiffness_matrix(pts, grid, tr, segments, b_r=RIB_W, h_r=RIB_H,
                         b_eff=B_EFF, composite=True):
    """Assemble Timoshenko + Saint-Venant rib-beam stiffness onto MITC4 plate DOFs (w, gx, gz)."""
    xs, zs = pts[grid[0], 0], pts[grid[:, 0], 1]
    ei, gj, kga = rib_section(b_r, h_r, b_eff, composite)
    n_dof = tr.shape[1]
    k_rib = csr_matrix((n_dof, n_dof))
    for (x0, z0), (x1, z1) in segments:
        l_seg = float(np.hypot(x1 - x0, z1 - z0))
        n_el = max(4, int(np.ceil(l_seg / 0.006)))
        tx, tz = (x1 - x0) / l_seg, (z1 - z0) / l_seg
        nx_v, nz_v = -tz, tx
        ds = l_seg / n_el
        phi = 12.0 * ei / (kga * ds**2)
        a, b, c, d = 12.0, 6.0 * ds, (4.0 + phi) * ds**2, (2.0 - phi) * ds**2
        ke_b = ei / (ds**3 * (1.0 + phi)) * np.array([
            [a, b, -a, b], [b, c, -b, d], [-a, -b, a, -b], [b, d, -b, c]
        ])
        ke_t = gj / ds * np.array([[1.0, -1.0], [-1.0, 1.0]])
        ke = np.zeros((6, 6))
        ke[np.ix_([0, 1, 3, 4], [0, 1, 3, 4])] = ke_b
        ke[np.ix_([2, 5], [2, 5])] = ke_t
        node_maps = []
        for s_v in np.linspace(0.0, 1.0, n_el + 1):
            px = float(np.clip(x0 + s_v * (x1 - x0), xs[0], xs[-1]))
            pz = float(np.clip(z0 + s_v * (z1 - z0), zs[0], zs[-1]))
            ix = min(len(xs) - 2, max(0, int(np.searchsorted(xs, px) - 1)))
            iz = min(len(zs) - 2, max(0, int(np.searchsorted(zs, pz) - 1)))
            fx = (px - xs[ix]) / (xs[ix + 1] - xs[ix])
            fz = (pz - zs[iz]) / (zs[iz + 1] - zs[iz])
            ws = [(grid[iz, ix], (1.0 - fx) * (1.0 - fz)),
                  (grid[iz, ix + 1], fx * (1.0 - fz)),
                  (grid[iz + 1, ix], (1.0 - fx) * fz),
                  (grid[iz + 1, ix + 1], fx * fz)]
            r_m, c_m, v_m = [], [], []
            for gidx, wt in ws:
                if wt < 1e-14:
                    continue
                r_m.append(0); c_m.append(3 * gidx);     v_m.append(wt)
                r_m.append(1); c_m.append(3 * gidx + 1); v_m.append(wt * tx)
                r_m.append(1); c_m.append(3 * gidx + 2); v_m.append(wt * tz)
                r_m.append(2); c_m.append(3 * gidx + 1); v_m.append(wt * nx_v)
                r_m.append(2); c_m.append(3 * gidx + 2); v_m.append(wt * nz_v)
            node_maps.append(coo_matrix((v_m, (r_m, c_m)), shape=(3, tr.shape[0])).tocsr() @ tr)
        for e_i in range(n_el):
            b_el = vstack([node_maps[e_i], node_maps[e_i + 1]], format='csr')
            k_rib = k_rib + b_el.T @ csr_matrix(ke) @ b_el
    return k_rib.tocsc()


@lru_cache(None)
def dual_strip(corner, ext_extra, inw_extra):
    """Virtual-work strip integration with simultaneous exterior (ext_extra) and
    interior (inw_extra) wall thickening over axial depth GUSSET_DEP.
    Matches ext_strip when inw_extra=0, inward_strip when ext_extra=0, and
    saddle.section identically when ext_extra=inw_extra=0.
    """
    r, d = corner - T / 2.0, DEPTH - T / 2.0
    tot = ext_extra + inw_extra
    b = T + tot - 2.0 * FILM_BREAK
    arm = r + (ext_extra - inw_extra) / 2.0
    assert FILM_H < GUSSET_DEP < d - r
    interval = np.pi / 256.0
    a = (np.arange(128) + 0.5) * interval
    radial = r * np.sin(a)
    y = d - r * (1.0 - np.cos(a))
    dl = np.full(len(a), r * interval)
    thick = np.full(len(a), T)
    for start, end, ex, inw in [(GUSSET_DEP, d - r, 0.0, 0.0), (FILM_H, GUSSET_DEP, ext_extra, inw_extra)]:
        a = np.r_[a, np.pi / 2.0, np.pi / 2.0]
        dl = np.r_[dl, [(end - start) / 2.0] * 2]
        y = np.r_[y, (start + end) / 2.0 + np.array([-1.0, 1.0]) * (end - start) / (2.0 * np.sqrt(3.0))]
        radial = np.r_[radial, [r + (ex - inw) / 2.0] * 2]
        thick = np.r_[thick, [T + ex + inw] * 2]
    halves = []
    for sign in (-1.0, 1.0):
        axial = np.array([np.cos(a), -sign * np.sin(a), np.zeros_like(a)])
        shear = np.array([sign * np.sin(a), np.cos(a), np.zeros_like(a)])
        bend = np.array([sign * y, arm - radial, np.ones_like(a)])
        flex = ((axial * (dl / thick)) @ axial.T +
                (shear * (dl / thick)) @ shear.T * 2.0 * (1.0 + J['nu']) * 6.0 / 5.0 +
                (bend * (12.0 * dl / thick**3)) @ bend.T) / E
        flex[0, 0] += 0.1 / (E * T)
        halves.append(flex)
    film = 2.0 * FILM_H * np.diag([2.7 / b, 1.0 / b, 12.0 / b**3]) / R['modulus_Pa']
    fore, aft = halves
    inv = np.linalg.inv(fore + aft + film)
    jump = np.array([[0.0, -d, 0.0, d], [1.0, arm, 1.0, arm], [0.0, 1.0, 0.0, 1.0]])
    m, n = np.array([[1.0, 0.0, 0.005], [1.0, 0.0, -0.005]])
    l_mat = np.column_stack([fore @ m, -aft @ n])
    g_mat = np.diag([m @ fore @ m, n @ aft @ n]) - l_mat.T @ inv @ l_mat
    u_mat = np.array([[0.0, d - 0.005, 0.0, 0.0], [0.0, 0.0, 0.0, d - 0.005]]) + l_mat.T @ inv @ jump
    return jump.T @ inv @ jump, inv @ jump, u_mat, g_mat, inv @ l_mat, b


def inward_strip(corner, extra):
    """Inward-only thickening wrapper around dual_strip."""
    return dual_strip(corner, 0.0, float(extra))


def assemble_ribbed(mm, corner, void_mode, sub, scale, *,
                    rib_scale=1.0, b_eff=B_EFF, composite=True, inward_corner=True):
    """Assemble paired ribbed MITC4 plates with 16-bolt collared perimeter, stepped lower return,
    and optional inward lower-left corner gusset.
    """
    assert void_mode in VOID_MODES and sub % 2 == 0
    intervals = []
    K_base, pads, D, length, weight = discretize(mm, corner, intervals=intervals)
    n = K_base.shape[0]

    if rib_scale > 0:
        captured = {}
        def cap(pts, grid, tr):
            captured['pts'] = pts; captured['grid'] = grid; captured['tr'] = tr
        orig_plate(mm * 0.001, corner, R['outer_flare']['foot_radius'], capture=cap)
        k_rib = rib_scale * rib_stiffness_matrix(
            captured['pts'], captured['grid'], captured['tr'],
            rib_segments(), RIB_W, RIB_H, b_eff=b_eff, composite=composite,
        )
        K_cover = K_base + k_rib
    else:
        K_cover = K_base

    B, W, film = section(corner, components=True)
    constants, stress, U, shoe, restore = section(corner, seats=True)
    inv = np.linalg.inv(W + film)
    intact = length.copy()

    void_idler = void_mode in ('idler', 'both')
    void_output = void_mode in ('output', 'both')
    rail_specs = [
        (1, -1, -IDLER_SPAN / 2, IDLER_SPAN / 2, 5, 0.0 if void_idler else None, 'lower'),
        (1,  1, -IDLER_SPAN / 2, IDLER_SPAN / 2, 5, None, 'upper'),
        (0, -1, Z_LO - CENTER[2], Z_HI - CENTER[2], COUNT,
         (OUTPUT_VOID_Z - CENTER[2]) if void_output else None, 'end'),
    ]
    grids = [np.linspace(lo, hi, nb * sub + 1) for (_, _, lo, hi, nb, _, _) in rail_specs]
    bridge = []
    for i, (ax, sd, lo0, hi0) in enumerate(intervals):
        for r_id, (rax, rsd, rlo, rhi, nb, vctr, _) in enumerate(rail_specs):
            if ax != rax or sd != rsd:
                continue
            a_lo, b_hi = max(lo0, rlo), min(hi0, rhi)
            if b_hi <= a_lo + 1e-12:
                continue
            gr = grids[r_id]
            pts_b = [a_lo, b_hi]
            if vctr is not None:
                vlo, vhi = vctr - R['defect_length'] / 2, vctr + R['defect_length'] / 2
                for vpt in (vlo, vhi):
                    if a_lo + 1e-12 < vpt < b_hi - 1e-12:
                        pts_b.append(vpt)
            pts_b.extend(gr[(gr > a_lo + 1e-12) & (gr < b_hi - 1e-12)])
            ends = np.sort(np.unique(np.round(pts_b, 12)))
            for lo, hi in zip(ends, ends[1:]):
                mid0 = (lo + hi) / 2
                is_lost = (vctr is not None) and (abs(mid0 - vctr) < R['defect_length'] / 2)
                if is_lost:
                    intact[i] -= (hi - lo)
                for s in (-1, 1):
                    mid = mid0 + s * (hi - lo) / (2 * np.sqrt(3))
                    bridge.append((i, (hi - lo) / 2, r_id, is_lost, mid))

    ids = np.array([b[0] for b in bridge], int)
    width = np.array([b[1] for b in bridge], float)
    rows_id = np.array([b[2] for b in bridge], int)
    lost = np.array([b[3] for b in bridge], bool)
    mid = np.array([b[4] for b in bridge], float)
    intact[abs(intact) < 1e-12] = 0
    expected_span = sum(rhi - rlo for (_, _, rlo, rhi, _, _, _) in rail_specs)
    expected_lost = R['defect_length'] * ((1 if void_idler else 0) + (1 if void_output else 0))
    assert abs(width.sum() - expected_span) < 1e-11
    assert abs(width[lost].sum() - expected_lost) < 1e-11
    untouched = length - np.bincount(ids, weights=width, minlength=len(length))
    untouched[abs(untouched) < 1e-12] = 0
    assert min(intact) >= 0 and min(untouched) >= 0

    k = np.zeros(n)
    k[TIES] = joint(np.zeros(8), J['preload_N'])[1]
    ties = diags(k)
    single = K_cover + ties + diags(np.r_[annulus(1), np.zeros(n - 3)])
    plate_m = bmat([[single, ties], [ties, single]], format='csr') + D.T @ kron(diags(intact), constants, format='csr') @ D

    # Build variable perimeter return sections ONLY on untouched (non-rail) sub-segments:
    #   - Z- for X_world in [RET_A, RET_B]: exterior stepped return ext_d(x)
    #   - Z- for X_world < GUSSET_X_END (when inward_corner): inward corner gusset inw_d(x),
    #     overlapping the [-264, -256] mm ramp cleanly via dual_strip(corner, ext_d, inw_d)!
    #   - X- untouched sub-segment below Z_LO (when inward_corner): inward +6 mm corner gusset
    ax_a, sd_a, lo_a, hi_a = np.array(intervals).T
    mid_c = (lo_a + hi_a) / 2.0
    c_ids_list, c_len_list, vals_list = [], [], []
    for i in range(len(intervals)):
        if untouched[i] <= 1e-12:
            continue
        if ax_a[i] == 1 and sd_a[i] < 0:
            xw = CENTER[0] + mid_c[i]
            ext_d = float(np.interp(xw, [RET_A, RET_L, RET_R, RET_B], [0.0, RET_DROP, RET_DROP, 0.0]))
            inw_d = float(np.interp(xw, [GUSSET_X_FULL, GUSSET_X_END], [GUSSET_T, 0.0])) if inward_corner else 0.0
            if ext_d > 0.0 or inw_d > 0.0:
                c_ids_list.append(i)
                c_len_list.append(untouched[i])
                vals_list.append(dual_strip(corner, ext_d, inw_d))
        elif inward_corner and ax_a[i] == 0 and sd_a[i] < 0:
            if CENTER[2] + lo_a[i] < Z_LO - 1e-6:
                c_ids_list.append(i)
                c_len_list.append(untouched[i])
                vals_list.append(inward_strip(corner, GUSSET_T))

    c_ids = np.array(c_ids_list, int)
    c_lens = np.array(c_len_list, float)
    varying = (c_ids, c_lens, *(np.array(t) for t in zip(*vals_list)))
    changed, clens, stiffness, _, _, _, _, _ = varying
    rrows = D[(4 * changed[:, None] + np.arange(4)).ravel()]
    plate_m = plate_m + rrows.T @ block_diag([
        csr_matrix((stiffness[k_i] - constants) * clens[k_i]) for k_i in range(len(changed))
    ], format='csr') @ rrows

    beams = [rail_beam(len(gr), hi - lo, scale) for gr, (_, _, lo, hi, _, _, _) in zip(grids, rail_specs)]
    row_offsets = np.cumsum([0] + [3 * len(gr) for gr in grids[:-1]])
    size = sum(3 * len(gr) for gr in grids)
    base = block_diag((plate_m, *beams), format='csr')
    def pad(m): return hstack((m, csr_matrix((m.shape[0], size))), format='csr')
    ends = pad(D[(ids[:, None] * 4 + np.arange(4)).ravel()])

    r_idx, c_idx, vals = [], [], []
    for k_i, (r_id, m_val) in enumerate(zip(rows_id, mid)):
        gr = grids[r_id]
        lf = max(0, min(len(gr) - 2, int(np.searchsorted(gr, m_val) - 1)))
        fr = (m_val - gr[lf]) / (gr[lf + 1] - gr[lf])
        c0 = 2 * n + int(row_offsets[r_id]) + 3 * lf
        r_idx.extend([2 * k_i, 2 * k_i, 2 * k_i + 1, 2 * k_i + 1])
        c_idx.extend([c0, c0 + 3, c0 + 1, c0 + 4])
        vals.extend([1 - fr, fr, 1 - fr, fr])
    interp = csr_matrix((vals, (r_idx, c_idx)), shape=(2 * len(mid), base.shape[0]))

    M = np.where(lost[:, None, None], np.eye(3), np.eye(3) - W @ inv)
    flex = M @ W
    root_k = np.linalg.inv(arm_flex() + ARM.T @ flex @ ARM)
    def blocks(arr_b): return block_diag([csr_matrix(arr_b[0]), *[csr_matrix(x) for x in arr_b[1:]]], format='csr')
    delta = blocks(ARM.T @ M @ B) @ ends - interp
    A = (base + delta.T @ blocks(width[:, None, None] * root_k) @ delta).tocsc()
    bare = (-(blocks(EDGES @ M[lost] @ B) @ ends[np.repeat(lost, 4)] -
              blocks(EDGES @ flex[lost] @ ARM @ root_k[lost]) @ delta[np.repeat(lost, 2)])
            if any(lost) else csr_matrix((0, A.shape[0])))
    bare_flex = EDGES @ (flex - flex @ ARM @ root_k @ ARM.T @ flex) @ EDGES.T

    seats = pad(csr_matrix(np.kron(weight, U)) @ D)
    _, _, _, _, seat_map, flexibility, _, _ = varying
    coeff = weight[changed]**2 / length[changed]
    seats += pad(csr_matrix(np.hstack(list((seat_map - U) * weight[changed, None, None]))) @ rrows)
    vert = shoe * sum(weight**2 / length) + np.ones((2, 2)) / 1e8 + np.einsum('i,ijk->jk', coeff, flexibility - shoe)

    Rb = eye(size, format='csr')[np.arange(size) % 3 != 2]
    n_rb = Rb.shape[0]
    L = vstack((pad(pads), seats, bare, hstack((csr_matrix((n_rb, 2 * n)), Rb))), format='csr')
    local = block_diag([csr_matrix(support_flex(1)), csr_matrix(vert),
                        *[csr_matrix(bare_flex[i] / width[i]) for i in np.flatnonzero(lost)],
                        csr_matrix((n_rb, n_rb))]).toarray()
    lu = splu(A, permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0, options={'SymmetricMode': True})
    H_mat = local.copy()
    for a_i in range(0, len(H_mat), 4):
        H_mat[:, a_i:a_i + 4] += L @ lu.solve(L[a_i:a_i + 4].T.toarray())
    assert abs(H_mat - H_mat.T).max() < 1e-10
    return dict(A=A, L=L, H=H_mat, local=local, lu=lu, n=n, sub=sub, ids=ids, rows_id=rows_id,
                lost=lost, width=width, mid=mid, delta=delta, root=root_k, W=W, inv=inv, B=B,
                D=D, stress=stress, restore=restore, length=length, weight=weight, intact=intact,
                untouched=untouched, intervals=intervals, void_mode=void_mode, scale=scale,
                varying=varying, rail_specs=rail_specs, grids=grids, include_end_rail=True)


def run_ribbed(a, contact, centroid, sign, *, temp=0, draw_N=4000., fit=0., share=.55):
    T_mat, Cadd, H_c, areas, radii, area, face_area, start = contact
    n = a['n']
    n_bolts = len(areas)
    draw_vec = np.broadcast_to(np.asarray(draw_N, float), (n_bolts,))
    rhs = np.zeros(a['A'].shape[0])
    for i, frac in enumerate((share, 1 - share)):
        rhs[i * n:i * n + 9].reshape(3, 3)[:, 1:] = 2 * frac * reactions(sign, centroid)[1] / S['reaction_bias']
    growth = GRIP * (F['cte_alloy'] - F['cte_steel']) * temp
    draw = draw_vec * (1 / KB + DEP / E * (1 / areas.sum(1) + 1 / area)) + growth
    fit_vec = np.broadcast_to(np.asarray(fit, float), (len(face_area),))
    offset = np.r_[np.full(4, P['cold_gap']), 0., 0., np.full(start - 6, R['film']),
                   fit_vec, -np.repeat(draw, areas.shape[1])]
    free = T_mat @ (a['L'] @ a['lu'].solve(rhs)) - offset
    p, motion, steps = solve_contact(H_c, free)
    reduced = T_mat.T @ p
    u = a['lu'].solve(rhs - a['L'].T @ reduced)
    residual = max(abs(a['A'] @ u + a['L'].T @ reduced - rhs))
    recovery = max(abs(T_mat @ (a['L'] @ u - a['local'] @ reduced) - offset - Cadd @ p - motion))
    work = abs(rhs @ u - u @ (a['A'] @ u) - p @ (offset + Cadd @ p) - reduced @ (a['local'] @ reduced))
    assert residual < 1e-4 and recovery < 1e-10 and work < 1e-6

    q = u[:2 * n].reshape(2, n)
    pull, _, ties, post = joint(q[:, TIES].sum(0), .7 * J['preload_N'])
    assert min(ties) > 0 and min(post) > 0

    ids, lost, w = a['ids'], a['lost'], a['width']
    bare = p[6:start].reshape(-1, 2)
    diff = (a['delta'] @ u).reshape(-1, 2)
    if any(lost):
        load_bare = bare @ EDGES / w[lost, None]
        diff[lost] += load_bare @ a['W'].T @ ARM
    root_f = np.einsum('ijk,ik->ij', a['root'], diff)
    line = root_f @ ARM.T
    if any(lost):
        line[lost] -= load_bare
    state = (a['D'] @ q.ravel()).reshape(-1, 4)
    gap = (state[ids[lost]] @ a['B'].T - line[lost] @ a['W'].T) @ EDGES.T + R['film'] if any(lost) else np.empty((0, 2))
    assert np.max(abs(gap.ravel() + motion[6:start]), initial=0.) < 1e-10

    # Keep rail-covered film separate from untouched variable-section film on cut cells!
    film_nom = state @ a['stress'].T + np.outer(a['weight'] / a['length'], a['restore'] @ p[4:6])
    film_var = film_nom.copy()
    widths_var = np.full(len(film_nom), WIDTH)
    changed, _, _, response, _, _, seat_force, land = a['varying']
    film_var[changed] = np.einsum('ijk,ik->ij', response, state[changed])
    film_var[changed] += (seat_force @ p[4:6]) * (a['weight'][changed] / a['length'][changed])[:, None]
    widths_var[changed] = land

    untouched = a['untouched']
    keep = untouched > 1e-12
    stress_all = np.vstack([film_var[keep], film_nom[ids[~lost]] - line[~lost] @ a['W'].T @ a['inv'].T])
    weights_all = np.r_[untouched[keep], w[~lost]]
    assert abs(sum(weights_all) - sum(a['intact'])) < 1e-10

    axis, side, lo, hi = np.array(a['intervals']).T
    centers = (lo + hi) / 2
    for i_k in np.flatnonzero(keep & (untouched < a['length'] - 1e-12)):
        ax_i, sd_i, lo_i, hi_i = axis[i_k], side[i_k], lo[i_k], hi[i_k]
        for rax, rsd, rlo, rhi, _, _, _ in a['rail_specs']:
            if rax == ax_i and rsd == sd_i and hi_i > rlo + 1e-12 and lo_i < rhi - 1e-12:
                if lo_i < rlo - 1e-12:
                    centers[i_k] = (lo_i + rlo) / 2
                elif hi_i > rhi + 1e-12:
                    centers[i_k] = (rhi + hi_i) / 2
    station = np.r_[centers[keep], a['mid'][~lost]]
    axial = np.r_[axis[keep], axis[ids[~lost]]]
    direction = np.r_[side[keep], side[ids[~lost]]]
    width_all = np.r_[widths_var[keep], np.full(sum(~lost), WIDTH)]
    peel = (stress_all[:, 1] / width_all + 6 * abs(stress_all[:, 2]) / width_all**2) / 1e6
    peak = peel.argmax()

    pressure = p[start:start + len(face_area)]
    seats = p[start + len(face_area):].reshape(areas.shape)
    tension = seats.sum(1)
    moment = (seats[:, :, None] * radii).sum(1)

    face_rows = []
    f_off = b_off = 0
    balance = []
    for r_id, (gr, (_, _, _, _, nb, _, _)) in enumerate(zip(a['grids'], a['rail_specs'])):
        cnt = 2 * len(gr)
        f_row = pressure[f_off:f_off + cnt].reshape(len(gr), 2)
        face_rows.append(f_row)
        f_off += cnt
        mask = a['rows_id'] == r_id
        which = slice(b_off, b_off + nb)
        b_off += nb
        balance.append([w[mask] @ root_f[mask, 0] - sum(tension[which]) + f_row.sum(),
                        w[mask] @ root_f[mask, 1] - sum(moment[which, 1]) + f_row.sum(0) @ [-OFF, OFF]])
    assert np.max(abs(np.array(balance))) < 1e-4, balance
    seam = weights_all @ stress_all[:, 1] + sum(tension) - sum(pressure) - bare.sum()
    error = max(abs(q[:, 0] * annulus(1)[0] + p[:4].reshape(2, 2).sum(1) + sum(pull) + seam))
    assert error < 1e-3, error

    diameter = C_CFG['core_diameter']
    demand = (tension / F['stress_area'] + 32 * np.linalg.norm(moment, axis=1) / (np.pi * diameter**3)) / 1e6
    pitches = pitch_compression(face_rows, a['sub'])
    dry_stations = [int((fr.sum(1) <= 1e-6).sum()) for fr in face_rows]
    tot_stations = sum(len(fr) for fr in face_rows)

    def rnd(v): return round(float(v), 6)
    def vec(v): return np.round(v, 5).tolist()

    edge_peel = {}
    for ax_k, sd_k, lbl in [(0, -1, 'X-'), (0, 1, 'X+'), (1, -1, 'Z-'), (1, 1, 'Z+')]:
        m = (axial == ax_k) & (direction == sd_k)
        edge_peel[lbl] = rnd(peel[m].max())
    local_idler = (axial == 1) & (abs(station) < .060)
    local_end = (axial == 0) & (direction < 0) & (station >= Z_LO - CENTER[2]) & (station <= Z_HI - CENTER[2])
    lower_out = (axial == 1) & (direction < 0) & (station < -.08)
    k_lo = np.flatnonzero(lower_out)[peel[lower_out].argmax()]

    return dict(
        steps=steps, residual_N=round(float(residual), 7), balance_N=round(float(error), 7),
        work_nJ=round(float(work) * 1e9, 2), recovery_pm=round(float(recovery) * 1e12, 3),
        tilt_mrad=vec(np.linalg.norm(q[:, :9].reshape(2, 3, 3)[:, :, 1:], axis=2) * 1000),
        peak_peel_MPa=rnd(peel[peak]), local_MPa=rnd(peel[local_idler].max()),
        end_local_MPa=rnd(peel[local_end].max()), edge_peel_MPa=edge_peel,
        edge=('X' if axial[peak] == 0 else 'Z') + ('+' if direction[peak] > 0 else '-'),
        station_mm=rnd(1000 * station[peak]),
        output_MPa=rnd(peel[k_lo]), output_x_mm=rnd(1000 * (station[k_lo] + CENTER[0])),
        shoe_N=vec(p[4:6]), pad_N=vec(p[:4]), seat_lift_mm=vec(-1000 * motion[4:6]),
        max_gap_um=rnd(gap.max() * 1e6) if gap.size else None, bare_N=rnd(bare.sum()),
        force_N=vec(tension), combined_MPa=rnd(max(demand)),
        seat_MPa=rnd(max((seats / areas).max(1) / 1e6)),
        thread_MPa=rnd(max(tension) / (THREAD * 1e6)),
        pitch_N=pitches.round(5).tolist(),
        open_faces=int(sum(pressure <= 1e-6)),
        dry_stations=dry_stations,
        dry_fraction=round(float(sum(dry_stations) / tot_stations), 6),
    )


def load_inputs(stage_parents=False):
    staged = {'tests/validation/end_clamp_seats.json': ROOT / 'builds/end_clamp/seats.json'} if stage_parents else {}
    return {f: sha(staged[f] if f in staged else f) for f in LOAD_FILES}


def study_cases(stage_parents=False):
    ref = load('tests/validation/flange_load.json')
    idler_lands = load('tests/validation/collar_seats.json')['collar']['seats']
    end_seats = (ROOT / 'builds/end_clamp/seats.json') if stage_parents else (ROOT / 'tests/validation/end_clamp_seats.json')
    end_lands = load(end_seats)['end_clamp']['seats']
    cases = {}

    # 1. Exact zero-rib control (reproduces end_clamp_cases.json to < 0.001 MPa) + ablations on 2mm/12/64.
    ablations = [
        ('ctrl_end16', 0.0, B_EFF, True, False),
        ('gusset_only', 0.0, B_EFF, True, True),
        ('ribs_only', 1.0, B_EFF, True, False),
        ('narrow_flange', 1.0, B_NARROW, True, True),
        ('uncoupled', 1.0, 0.0, False, True),
    ]
    for tag, r_sc, bf, comp, inw in ablations:
        a = assemble_ribbed(2, ref['corner'], 'idler', 12, .65,
                            rib_scale=r_sc, b_eff=bf, composite=comp, inward_corner=inw)
        pads = flexible_end(a, idler_lands, end_lands, 64, 96, 64)
        for sign in (-1, 1):
            cases[f'{tag}/2/12/64/idler/{sign}/nominal'] = run_ribbed(a, pads, ref['centroid'], sign)
        print('ablation', tag, len(cases), flush=True)
        del a

    # 2. Primary ribbed16 mesh/patch/damage convergence & thermal/load corners.
    for mm, sub, bands_list in [(5, 4, [16]), (3, 8, [36]), (2, 12, [64, 100]), (1.5, 12, [64])]:
        for void_mode in VOID_MODES:
            if mm != 2 and void_mode not in ('idler', 'output'):
                continue
            a = assemble_ribbed(mm, ref['corner'], void_mode, sub, .65,
                                rib_scale=1.0, b_eff=B_EFF, composite=True, inward_corner=True)
            for bands in bands_list:
                if bands == 100 and void_mode not in ('idler', 'output'):
                    continue
                pads = flexible_end(a, idler_lands, end_lands, bands,
                                    96 if bands >= 64 else 48, 64 if bands >= 64 else 32)
                for sign in (-1, 1):
                    cases[f'ribbed16/{mm}/{sub}/{bands}/{void_mode}/{sign}/nominal'] = run_ribbed(
                        a, pads, ref['centroid'], sign, temp=0, draw_N=4000., fit=0., share=.55)
                    if mm == 2 and bands == 64:
                        cases[f'ribbed16/{mm}/{sub}/{bands}/{void_mode}/{sign}/balanced'] = run_ribbed(
                            a, pads, ref['centroid'], sign, temp=0, draw_N=4000., fit=0., share=.50)
                        cases[f'ribbed16/{mm}/{sub}/{bands}/{void_mode}/{sign}/hot_proud'] = run_ribbed(
                            a, pads, ref['centroid'], sign, temp=100, draw_N=4000. * 1.15, fit=-20e-6, share=.55)
                        cases[f'ribbed16/{mm}/{sub}/{bands}/{void_mode}/{sign}/cold_recess'] = run_ribbed(
                            a, pads, ref['centroid'], sign, temp=-50, draw_N=4000. * .85, fit=20e-6, share=.55)
                        for draw_kN in (4.5, 5.0):
                            cases[f'ribbed16/{mm}/{sub}/{bands}/{void_mode}/{sign}/draw{draw_kN:.1f}'] = run_ribbed(
                                a, pads, ref['centroid'], sign, temp=0, draw_N=draw_kN * 1000., fit=0., share=.55)
            print('cases', mm, void_mode, len(cases), flush=True)
            del a

    return dict(cases=cases)


def study_wave(stage_parents=False):
    """Verify 16-bolt 8-phase 56 mm waviness across ribbed covers & corner gusset
    at +/-5 um and +/-2 um flatness and all 6 symmetric cold/hot scatter corners.
    """
    ref = load('tests/validation/flange_load.json')
    idler_lands = load('tests/validation/collar_seats.json')['collar']['seats']
    end_seats = (ROOT / 'builds/end_clamp/seats.json') if stage_parents else (ROOT / 'tests/validation/end_clamp_seats.json')
    end_lands = load(end_seats)['end_clamp']['seats']
    pats = draw_patterns()
    cases = {}
    draw_sets = {
        'u4.5': np.full(16, 4500.),
        'c5.0': np.array([4500, 4500, 5000, 4500, 4500, 4500, 4500, 5000, 4500, 4500,
                          4500, 4500, 5000, 5000, 4500, 4500], float),
        'u5.0': np.full(16, 5000.),
    }
    for void_mode in ('none', 'idler', 'output'):
        for sub in (12, 36):
            a = assemble_ribbed(2, ref['corner'], void_mode, sub, .65,
                                rib_scale=1.0, b_eff=B_EFF, composite=True, inward_corner=True)
            pads = flexible_end(a, idler_lands, end_lands, 64, 96, 64)
            if sub == 12:
                trials = list(product((5, 2), draw_sets, range(8), (-1, 1), WAVE_CORNERS))
            else:
                prev = {k: v for k, v in cases.items() if k.startswith(f'{void_mode}/12/')}
                keys = set()
                for amp_um, dname in product((5, 2), draw_sets):
                    sub_prev = {k: v for k, v in prev.items() if k.startswith(f'{void_mode}/12/{amp_um}/{dname}/')}
                    keys.add(min(sub_prev, key=lambda k: min(sub_prev[k]['pitch_N'])))
                    keys.add(min(sub_prev, key=lambda k: min(sub_prev[k]['pitch_N'][10:])))
                    keys.add(max(sub_prev, key=lambda k: sub_prev[k]['dry_fraction']))
                    keys.add(max(sub_prev, key=lambda k: max(sub_prev[k]['force_N'])))
                    keys.add(max(sub_prev, key=lambda k: sub_prev[k]['combined_MPa']))
                    keys.add(max(sub_prev, key=lambda k: sub_prev[k]['seat_MPa']))
                trials = []
                for key in sorted(keys):
                    _, _, amp_s, dname, ph_s, sg_s, ck = key.split('/')
                    trials.append((int(amp_s), dname, int(ph_s), int(sg_s), ck))
            for amp_um, dname, phase, sign, corner_k in trials:
                temp, pat_name = WAVE_CORNERS[corner_k]
                draw_vec = draw_sets[dname] * (1 + .15 * pats[pat_name])
                fit_vec = wave_field(a['grids'], amp_um * 1e-6, phase)
                v = run_ribbed(a, pads, ref['centroid'], sign, temp=temp, draw_N=draw_vec, fit=fit_vec, share=.55)
                key = f'{void_mode}/{sub}/{amp_um}/{dname}/{phase}/{sign}/{corner_k}'
                cases[key] = dict(
                    pitch_N=v['pitch_N'], force_N=v['force_N'],
                    peak_peel_MPa=v['peak_peel_MPa'], edge_peel_MPa=v['edge_peel_MPa'],
                    tilt_mrad=v['tilt_mrad'],
                    combined_MPa=v['combined_MPa'], seat_MPa=v['seat_MPa'], thread_MPa=v['thread_MPa'],
                    dry_stations=v['dry_stations'], dry_fraction=v['dry_fraction'],
                    residual_N=v['residual_N'], balance_N=v['balance_N'],
                    work_nJ=v['work_nJ'], recovery_pm=v['recovery_pm'],
                )
            print('wave', void_mode, sub, len(cases), flush=True)
            del a
    return dict(cases=cases)


STUDIES = {'cases': study_cases, 'wave': study_wave}


def package(name, stage_parents=False):
    before = load_inputs(stage_parents)
    data = STUDIES[name](stage_parents)
    assert load_inputs(stage_parents) == before
    return dict(inputs=before, **data)


if __name__ == '__main__':
    assert __debug__
    WORK.mkdir(exist_ok=True)
    stage = '--stage' in sys.argv
    stage_parents = '--stage-parents' in sys.argv
    selected = [k for k in sys.argv[1:] if k in STUDIES] or list(STUDIES)
    for name in selected:
        out = package(name, stage_parents)
        if stage:
            (WORK / f'{name}.json').write_bytes(
                (json.dumps(out, indent=2, allow_nan=False) + '\n').replace('\n', '\r\n').encode('utf-8')
            )
        else:
            assert out == load(f'tests/validation/cover_ribs_{name}.json'), name
