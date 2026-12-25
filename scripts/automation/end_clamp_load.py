"""Coupled 16-bolt perimeter solver: Z-/Z+ idler rails, X- output-end rail, and stepped lower return."""
import sys, json
from itertools import product
from scipy.sparse import block_diag, bmat, diags, kron, vstack, csr_matrix, hstack, eye
from scipy.sparse.linalg import splu
from scipy.linalg import block_diag as dense_bd
from end_clamp_layout import (ROOT, WORK, E_CFG, C_CFG, F, DEP, PITCH, HEIGHT, X, Y, Z,
                              COUNT, SPAN, ZC, Z_LO, Z_HI, X_END, X_BOLT, STATIONS_Z,
                              IDLER_SPAN, IDLER_STATIONS, FIT_AMP, OUTPUT_VOID_Z, np)
from return_layout import CENTER, A as RET_A, B as RET_B, LEFT as RET_L, RIGHT as RET_R, DROP as RET_DROP
from return_load import strip, sections
from collar_load import (discretize, section, joint, annulus, support_flex, arm_flex,
                         lands_at, bearing, reactions, solve_contact, TIES, P, R, S, E, J,
                         WIDTH, LEVER, ARM, EDGES, OFF, KB, GRIP, load, sha)
from collar_window import spokes, THREAD

VOID_MODES = ('none', 'idler', 'output', 'both')
LOAD_FILES = [
    'engineering/powertrain/end_clamp.json', 'engineering/powertrain/return.json',
    'engineering/powertrain/saddle.json', 'engineering/powertrain/joints.json',
    'engineering/powertrain/collar.json', 'engineering/powertrain/flange.json',
    'engineering/powertrain/transfer.json', 'engineering/hardpoints.json',
    'engineering/vehicle_spec.json', 'tests/validation/collar_seats.json',
    'tests/validation/flange_load.json', 'tests/validation/end_clamp_seats.json',
]
LOAD_FILES += ['scripts/automation/' + k + '.py' for k in (
    'end_clamp_layout', 'end_clamp_load', 'return_layout', 'return_load',
    'collar_load', 'collar_spatial', 'collar_window', 'flange_layout', 'flange_load',
    'saddle', 'saddle_layout', 'joints', 'bond', 'housing', 'support', 'transfer',
    'section', 'linkage')]


def rail_beam(nn, span_len, scale):
    """Free Timoshenko + Saint-Venant rail beam of arbitrary span and node count."""
    dx = span_len / (nn - 1)
    inertia = HEIGHT * DEP**3 / 12
    g_mod = E / (2 * (1 + J['nu']))
    torsion = HEIGHT * DEP**3 * (1 / 3 - .21 * DEP / HEIGHT * (1 - (DEP / HEIGHT)**4 / 12))
    phi = 12 * E * inertia / (g_mod * 5 / 6 * HEIGHT * DEP * dx**2)
    a, b, c, d = 12, 6 * dx, (4 + phi) * dx**2, (2 - phi) * dx**2
    elem = E * inertia / (dx**3 * (1 + phi)) * np.array([
        [a, b, -a, b], [b, c, -b, d], [-a, -b, a, -b], [b, d, -b, c]])
    k = np.zeros((3 * nn, 3 * nn))
    for j in range(nn - 1):
        ix = j * 3 + np.array([0, 2, 3, 5])
        k[np.ix_(ix, ix)] += elem
        ix = j * 3 + np.array([1, 4])
        k[np.ix_(ix, ix)] += g_mod * torsion / dx * np.array([[1, -1], [-1, 1]])
    return k * scale / 2


def assemble_end(mm, corner, void_mode, sub, scale, *, include_end_rail=True, return_sections=sections):
    """Assemble paired MITC4 plates with Z-, Z+ idler rails, optional X- output-end rail,
    stepped lower return, and unilateral void/shoe/fork condensation.
    """
    assert void_mode in VOID_MODES and sub % 2 == 0
    intervals = []
    K, pads, D, length, weight = discretize(mm, corner, intervals=intervals)
    n = K.shape[0]
    B, W, film = section(corner, components=True)
    constants, stress, U, shoe, restore = section(corner, seats=True)
    inv = np.linalg.inv(W + film)
    intact = length.copy()

    void_idler = void_mode in ('idler', 'both')
    void_output = void_mode in ('output', 'both')
    rail_specs = [
        (1, -1, -IDLER_SPAN / 2, IDLER_SPAN / 2, 5, 0.0 if void_idler else None, 'lower'),
        (1,  1, -IDLER_SPAN / 2, IDLER_SPAN / 2, 5, None, 'upper'),
    ]
    if include_end_rail:
        rail_specs.append((0, -1, Z_LO - CENTER[2], Z_HI - CENTER[2], COUNT,
                           (OUTPUT_VOID_Z - CENTER[2]) if void_output else None, 'end'))
    else:
        assert not void_output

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
            pts = [a_lo, b_hi]
            if vctr is not None:
                vlo, vhi = vctr - R['defect_length'] / 2, vctr + R['defect_length'] / 2
                for vpt in (vlo, vhi):
                    if a_lo + 1e-12 < vpt < b_hi - 1e-12:
                        pts.append(vpt)
            pts.extend(gr[(gr > a_lo + 1e-12) & (gr < b_hi - 1e-12)])
            ends = np.sort(np.unique(np.round(pts, 12)))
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
    expected_span = sum(hi - lo for (_, _, lo, hi, _, _, _) in rail_specs)
    expected_lost = (int(void_idler) + int(void_output)) * R['defect_length']
    assert abs(width.sum() - expected_span) < 1e-11
    assert abs(width[lost].sum() - expected_lost) < 1e-11
    intact[abs(intact) < 1e-12] = 0
    assert min(intact) >= 0

    k = np.zeros(n)
    k[TIES] = joint(np.zeros(8), J['preload_N'])[1]
    ties = diags(k)
    single = K + ties + diags(np.r_[annulus(1), np.zeros(n - 3)])
    plate = bmat([[single, ties], [ties, single]], format='csr') + D.T @ kron(diags(intact), constants, format='csr') @ D

    varying = None
    if return_sections:
        varying = return_sections(corner, intervals)
        changed, stiffness, _, _, _, _, _ = varying
        assert not np.intersect1d(changed, ids).size
        rrows = D[(4 * changed[:, None] + np.arange(4)).ravel()]
        correction = block_diag([csr_matrix((stiffness[k_i] - constants) * length[changed[k_i]])
                                 for k_i in range(len(changed))], format='csr')
        plate = plate + rrows.T @ correction @ rrows

    beams = [rail_beam(len(gr), hi - lo, scale) for gr, (_, _, lo, hi, _, _, _) in zip(grids, rail_specs)]
    row_offsets = np.cumsum([0] + [3 * len(gr) for gr in grids[:-1]])
    size = sum(3 * len(gr) for gr in grids)
    base = block_diag((plate, *beams), format='csr')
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
    vert = shoe * sum(weight**2 / length) + np.ones((2, 2)) / 1e8
    if varying:
        _, _, _, seat_map, flexibility, _, _ = varying
        coeff = weight[changed]**2 / length[changed]
        seats += pad(csr_matrix(np.hstack(list((seat_map - U) * weight[changed, None, None]))) @ rrows)
        vert += np.einsum('i,ijk->jk', coeff, flexibility - shoe)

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
                intervals=intervals, void_mode=void_mode, scale=scale, varying=varying,
                rail_specs=rail_specs, grids=grids, include_end_rail=include_end_rail)


def flexible_end(a, idler_lands, end_lands, bands, angles=96, bins=64):
    """Build contact matrix with face springs on all active rails and flexible collars on all bolts."""
    grids = a['grids']
    rail_specs = a['rail_specs']
    tot_nodes = sum(len(gr) for gr in grids)
    n_rb = 2 * tot_nodes
    start = len(a['H']) - n_rb
    assert start == 6 + 2 * sum(a['lost'])
    face = np.kron(np.eye(tot_nodes), [[-1., OFF], [-1., -OFF]])
    area = PITCH * HEIGHT - np.pi * F['bore']**2

    def f_areas(nn, sp):
        dx = sp / (nn - 1)
        tr = np.full(nn, dx)
        tr[[0, -1]] /= 2
        return np.repeat(tr, 2) * area / (2 * PITCH)

    face_area = np.concatenate([f_areas(len(gr), hi - lo)
                                for gr, (_, _, lo, hi, _, _, _) in zip(grids, rail_specs)])
    n_bolts = sum(nb for (*_, nb, _, _) in rail_specs)
    assert abs(face_area.sum() - n_bolts * area) < 1e-12
    seat = np.zeros((n_bolts * bands, n_rb))
    areas, radii, parts = [], [], []
    b_idx = 0
    rb_off = 0
    for r_id, (gr, (_, _, lo, hi, nb, _, tag)) in enumerate(zip(grids, rail_specs)):
        if tag == 'end':
            centers = STATIONS_Z - CENTER[2]
            src_lands = end_lands
        else:
            centers = IDLER_STATIONS - X
            src_lands = idler_lands[r_id * 5:(r_id + 1) * 5]
        for k_b in range(nb):
            patches = []
            ar, rr, sh = lands_at(src_lands[k_b], bands, gr, centers[k_b], patches=patches)
            mat = bearing(ar, rr, C_CFG['core_diameter'])
            for radius in (F['head'], F['nut_radius'] * np.cos(np.pi / 6)):
                flx = spokes(patches, radius, angles, bins)
                assert np.linalg.eigvalsh(flx).min() > -1e-18
                mat = mat + flx
            areas.append(ar)
            radii.append(rr)
            parts.append(mat)
            seat[b_idx * bands:(b_idx + 1) * bands, rb_off:rb_off + 2 * len(gr)] = sh
            b_idx += 1
        rb_off += 2 * len(gr)
    areas = np.array(areas)
    radii = np.array(radii)
    T_mat = dense_bd(np.eye(start), np.vstack([face, seat]))
    Cadd = dense_bd(np.zeros((start, start)), np.diag(DEP / (E * face_area)), *parts)
    H_c = T_mat @ a['H'] @ T_mat.T + Cadd
    np.linalg.cholesky(H_c)
    return T_mat, Cadd, H_c, areas, radii, area, face_area, start


def pitch_compression(face_rows, sub):
    """Per-pitch face compression across all rails, splitting interior boundaries equally."""
    out = []
    for row in face_rows:
        u = row.sum(1)
        nb = (len(u) - 1) // sub
        totals = u[:-1].reshape(nb, sub).sum(1)
        totals[-1] += u[-1]
        boundary = u[sub:-1:sub] / 2
        totals[1:] -= boundary
        totals[:-1] += boundary
        assert abs(totals.sum() - u.sum()) < 1e-5
        out.append(totals)
    return np.concatenate(out)


def run_end(a, contact, centroid, sign, *, temp=0, draw_N=4000., fit=0., share=.55):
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

    film = state @ a['stress'].T + np.outer(a['weight'] / a['length'], a['restore'] @ p[4:6])
    widths = np.full(len(film), WIDTH)
    if a['varying']:
        changed, _, response, _, _, seat_force, land = a['varying']
        film[changed] = np.einsum('ijk,ik->ij', response, state[changed])
        film[changed] += (seat_force @ p[4:6]) * (a['weight'][changed] / a['length'][changed])[:, None]
        widths[changed] = land
    untouched = a['length'] - np.bincount(ids, weights=w, minlength=len(film))
    assert min(untouched) > -1e-11
    keep = untouched > 1e-12
    stress = np.vstack([film[keep], film[ids[~lost]] - line[~lost] @ a['W'].T @ a['inv'].T])
    weights = np.r_[untouched[keep], w[~lost]]
    assert abs(sum(weights) - sum(a['intact'])) < 1e-10

    axis, side, lo, hi = np.array(a['intervals']).T
    centers = (lo + hi) / 2
    # Assign cut-cell outboard residuals cleanly to their uncovered sub-segment.
    for i_k in np.flatnonzero(keep & (untouched < a['length'] - 1e-12)):
        ax_i, sd_i, lo_i, hi_i = axis[i_k], side[i_k], lo[i_k], hi[i_k]
        # Find rail bounds on this edge.
        for rax, rsd, rlo, rhi, _, _, _ in a['rail_specs']:
            if rax == ax_i and rsd == sd_i and hi_i > rlo + 1e-12 and lo_i < rhi - 1e-12:
                if lo_i < rlo - 1e-12:
                    centers[i_k] = (lo_i + rlo) / 2
                elif hi_i > rhi + 1e-12:
                    centers[i_k] = (rhi + hi_i) / 2
    station = np.r_[centers[keep], a['mid'][~lost]]
    axial = np.r_[axis[keep], axis[ids[~lost]]]
    direction = np.r_[side[keep], side[ids[~lost]]]
    width_all = np.r_[widths[keep], widths[ids[~lost]]]
    peel = (stress[:, 1] / width_all + 6 * abs(stress[:, 2]) / width_all**2) / 1e6
    peak = peel.argmax()

    pressure = p[start:start + len(face_area)]
    seats = p[start + len(face_area):].reshape(areas.shape)
    tension = seats.sum(1)
    moment = (seats[:, :, None] * radii).sum(1)

    # Split face reactions by rail row and check free-rail force & twist balance per row!
    face_rows = []
    f_off = 0
    b_off = 0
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
    seam = weights @ stress[:, 1] + sum(tension) - sum(pressure) - bare.sum()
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


def holddown_negative_control(idler_lands, end_lands, ref):
    """Negative screening control: 4 discrete vertical M6 hold-down bolts at +/-5 mm
    on the lower return (X = -236.5, -219.5 mm) pry the un-clamped split open.
    """
    cfg = E_CFG['holddown_control']
    corner, centroid = ref['corner'], ref['centroid']
    intervals = []
    K, pads, D, length, _ = discretize(2, corner, intervals=intervals)
    n = K.shape[0]
    B, W, film = section(corner, components=True)
    constants, stress, U, shoe, restore = section(corner, seats=True)
    inv = np.linalg.inv(W + film)
    intact = length.copy()
    sub = 12
    axis_a, side_a, lo_a, hi_a = np.array(intervals).T
    xw = CENTER[0] + (lo_a + hi_a) / 2

    pad_edges = np.linspace(-0.260, -0.196, 5)
    w_pads = []
    for p0, p1 in zip(pad_edges[:-1], pad_edges[1:]):
        wv = np.zeros(len(intervals))
        for i, (ax, sd, lo0, hi0) in enumerate(intervals):
            if ax == 1 and sd < 0:
                a0, b0 = CENTER[0] + lo0, CENTER[0] + hi0
                wv[i] = max(0.0, min(b0, p1) - max(a0, p0)) / (p1 - p0)
        assert abs(wv.sum() - 1.0) < 1e-10
        w_pads.append(wv)

    half_fp = cfg['footprint_width'] / 2
    w_bolts = []
    for xb in cfg['x_stations']:
        wv = np.zeros(len(intervals))
        for i, (ax, sd, lo0, hi0) in enumerate(intervals):
            if ax == 1 and sd < 0:
                a0, b0 = CENTER[0] + lo0, CENTER[0] + hi0
                wv[i] = max(0.0, min(b0, xb + half_fp) - max(a0, xb - half_fp)) / cfg['footprint_width']
        assert abs(wv.sum() - 1.0) < 1e-10
        w_bolts.append(wv)

    rail_specs = [
        (1, -1, -IDLER_SPAN / 2, IDLER_SPAN / 2, 5, 0.0, 'lower'),
        (1,  1, -IDLER_SPAN / 2, IDLER_SPAN / 2, 5, None, 'upper'),
        (0, -1, Z_LO - CENTER[2], Z_HI - CENTER[2], COUNT, None, 'end'),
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
            pts = [a_lo, b_hi]
            if vctr is not None:
                for vpt in (vctr - R['defect_length'] / 2, vctr + R['defect_length'] / 2):
                    if a_lo + 1e-12 < vpt < b_hi - 1e-12:
                        pts.append(vpt)
            pts.extend(gr[(gr > a_lo + 1e-12) & (gr < b_hi - 1e-12)])
            ends = np.sort(np.unique(np.round(pts, 12)))
            for lo, hi in zip(ends, ends[1:]):
                mid0 = (lo + hi) / 2
                is_lost = (vctr is not None) and (abs(mid0 - vctr) < R['defect_length'] / 2)
                if is_lost:
                    intact[i] -= (hi - lo)
                for s in (-1, 1):
                    bridge.append((i, (hi - lo) / 2, r_id, is_lost, mid0 + s * (hi - lo) / (2 * np.sqrt(3))))
    ids = np.array([b[0] for b in bridge], int)
    width = np.array([b[1] for b in bridge], float)
    rows_id = np.array([b[2] for b in bridge], int)
    lost = np.array([b[3] for b in bridge], bool)
    mid = np.array([b[4] for b in bridge], float)
    intact[abs(intact) < 1e-12] = 0

    k = np.zeros(n)
    k[TIES] = joint(np.zeros(8), J['preload_N'])[1]
    ties = diags(k)
    single = K + ties + diags(np.r_[annulus(1), np.zeros(n - 3)])
    plate = bmat([[single, ties], [ties, single]], format='csr') + D.T @ kron(diags(intact), constants, format='csr') @ D
    varying = sections(corner, intervals)
    changed, stiffness, resp_r, seat_r, flex_r, rest_r, land_r = varying
    rrows = D[(4 * changed[:, None] + np.arange(4)).ravel()]
    plate = plate + rrows.T @ block_diag([csr_matrix((stiffness[k_i] - constants) * length[changed[k_i]])
                                          for k_i in range(len(changed))], format='csr') @ rrows

    beams = [rail_beam(len(gr), hi - lo, .65) for gr, (_, _, lo, hi, _, _, _) in zip(grids, rail_specs)]
    row_offsets = np.cumsum([0] + [3 * len(gr) for gr in grids[:-1]])
    size = sum(3 * len(gr) for gr in grids)
    base = block_diag((plate, *beams), format='csr')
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
    bare = -(blocks(EDGES @ M[lost] @ B) @ ends[np.repeat(lost, 4)] -
             blocks(EDGES @ flex[lost] @ ARM @ root_k[lost]) @ delta[np.repeat(lost, 2)])
    bare_flex = EDGES @ (flex - flex @ ARM @ root_k @ ARM.T @ flex) @ EDGES.T

    def make_seat_op(wv):
        op = pad(csr_matrix(np.kron(wv, U)) @ D)
        op += pad(csr_matrix(np.hstack(list((seat_r - U) * wv[changed, None, None]))) @ rrows)
        return op

    def g_cross(wa, wb):
        return shoe * sum(wa * wb / length) + np.einsum('i,ijk->jk', wa[changed] * wb[changed] / length[changed], flex_r - shoe)

    n_p, n_b = len(w_pads), len(w_bolts)
    v_ops = [make_seat_op(w) for w in w_pads] + [-make_seat_op(w) for w in w_bolts]
    v_w = [(+1.0, w) for w in w_pads] + [(-1.0, w) for w in w_bolts]
    n_v = 2 * (n_p + n_b)
    V_mat = np.zeros((n_v, n_v))
    for i, (si, wi) in enumerate(v_w):
        for j, (sj, wj) in enumerate(v_w):
            V_mat[2 * i:2 * i + 2, 2 * j:2 * j + 2] = si * sj * g_cross(wi, wj) + si * sj * np.ones((2, 2)) / 1e8
    c_bolt = cfg['grip'] / (J['steel_Pa'] * F['stress_area']) + cfg['thread_depth'] / (E * cfg['thread_area'])
    for i in range(n_b):
        V_mat[2 * (n_p + i), 2 * (n_p + i)] += c_bolt
        V_mat[2 * (n_p + i) + 1, 2 * (n_p + i) + 1] += c_bolt

    Rb = eye(size, format='csr')[np.arange(size) % 3 != 2]
    n_rb = Rb.shape[0]
    L = vstack((pad(pads), *v_ops, bare, hstack((csr_matrix((n_rb, 2 * n)), Rb))), format='csr')
    local = block_diag([csr_matrix(support_flex(1)), csr_matrix(V_mat),
                        *[csr_matrix(bare_flex[i] / width[i]) for i in np.flatnonzero(lost)],
                        csr_matrix((n_rb, n_rb))]).toarray()
    lu = splu(A, permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0, options={'SymmetricMode': True})
    H_mat = local.copy()
    for a_i in range(0, len(H_mat), 4):
        H_mat[:, a_i:a_i + 4] += L @ lu.solve(L[a_i:a_i + 4].T.toarray())

    start = len(H_mat) - n_rb
    tot_nodes = sum(len(gr) for gr in grids)
    face = np.kron(np.eye(tot_nodes), [[-1., OFF], [-1., -OFF]])
    area = PITCH * HEIGHT - np.pi * F['bore']**2
    def f_areas(nn, sp):
        dx = sp / (nn - 1)
        tr = np.full(nn, dx)
        tr[[0, -1]] /= 2
        return np.repeat(tr, 2) * area / (2 * PITCH)
    face_area = np.concatenate([f_areas(len(gr), hi - lo) for gr, (_, _, lo, hi, _, _, _) in zip(grids, rail_specs)])
    bands = 64
    seat_mat = np.zeros((16 * bands, n_rb))
    areas, radii, parts = [], [], []
    b_idx = 0
    rb_off = 0
    for r_id, (gr, (_, _, lo, hi, nb, _, tag)) in enumerate(zip(grids, rail_specs)):
        centers = STATIONS_Z - CENTER[2] if tag == 'end' else IDLER_STATIONS - X
        src_lands = end_lands if tag == 'end' else idler_lands[r_id * 5:(r_id + 1) * 5]
        for k_b in range(nb):
            patches = []
            ar, rr, sh = lands_at(src_lands[k_b], bands, gr, centers[k_b], patches=patches)
            mat = bearing(ar, rr, C_CFG['core_diameter'])
            for radius in (F['head'], F['nut_radius'] * np.cos(np.pi / 6)):
                mat = mat + spokes(patches, radius, 96, 64)
            areas.append(ar)
            radii.append(rr)
            parts.append(mat)
            seat_mat[b_idx * bands:(b_idx + 1) * bands, rb_off:rb_off + 2 * len(gr)] = sh
            b_idx += 1
        rb_off += 2 * len(gr)
    areas, radii = np.array(areas), np.array(radii)
    T_mat = dense_bd(np.eye(start), np.vstack([face, seat_mat]))
    Cadd = dense_bd(np.zeros((start, start)), np.diag(DEP / (E * face_area)), *parts)
    H_c = T_mat @ H_mat @ T_mat.T + Cadd

    # Calibrate hd_draw on the coupled unloaded system (rhs=0) so the four vertical
    # M6 hold-down bolts achieve the nominal cfg['preload_N'] (2,500 N) average unloaded tension.
    draw_rail_0 = 4000.0 * (1 / KB + DEP / E * (1 / areas.sum(1) + 1 / area))
    def _solve_hd(sign_val, hd_draw_m):
        rhs = np.zeros(A.shape[0])
        if sign_val != 0:
            for i, frac in enumerate((.55, .45)):
                rhs[i * n:i * n + 9].reshape(3, 3)[:, 1:] = 2 * frac * reactions(sign_val, centroid)[1] / S['reaction_bias']
        offset = np.r_[np.full(4, P['cold_gap']), np.zeros(2 * n_p), np.full(2 * n_b, -hd_draw_m),
                       np.full(start - 4 - n_v, R['film']), np.zeros(len(face_area)), -np.repeat(draw_rail_0, bands)]
        free = T_mat @ (L @ lu.solve(rhs)) - offset
        p, motion, steps_c = solve_contact(H_c, free)
        reduced = T_mat.T @ p
        u = lu.solve(rhs - L.T @ reduced)
        residual = max(abs(A @ u + L.T @ reduced - rhs))
        recovery = max(abs(T_mat @ (L @ u - local @ reduced) - offset - Cadd @ p - motion))
        work = abs(rhs @ u - u @ (A @ u) - p @ (offset + Cadd @ p) - reduced @ (local @ reduced))
        assert residual < 1e-4 and recovery < 1e-10 and work < 1e-6
        q = u[:2 * n].reshape(2, n)
        pull, _, ties_f, post_f = joint(q[:, TIES].sum(0), .7 * J['preload_N'])
        assert min(ties_f) > 0 and min(post_f) > 0
        bare_p = p[4 + n_v:start].reshape(-1, 2)
        diff = (delta @ u).reshape(-1, 2)
        load_bare = bare_p @ EDGES / width[lost, None]
        diff[lost] += load_bare @ W.T @ ARM
        rt = np.einsum('ijk,ik->ij', root_k, diff)
        line = rt @ ARM.T
        line[lost] -= load_bare
        state = (D @ q.ravel()).reshape(-1, 4)
        flm = state @ stress.T
        widths = np.full(len(flm), WIDTH)
        flm[changed] = np.einsum('ijk,ik->ij', resp_r, state[changed])
        widths[changed] = land_r
        unchanged = np.ones(len(flm), bool)
        unchanged[changed] = False
        for idx_v, (sv, wv) in enumerate(v_w):
            fv = p[4 + 2 * idx_v:4 + 2 * idx_v + 2]
            if np.any(wv[unchanged]):
                flm[unchanged] += sv * np.outer(wv[unchanged] / length[unchanged], restore @ fv)
            flm[changed] += sv * ((rest_r @ fv) * (wv[changed] / length[changed])[:, None])
        untouched = length - np.bincount(ids, weights=width, minlength=len(flm))
        keep = untouched > 1e-12
        st = np.vstack([flm[keep], flm[ids[~lost]] - line[~lost] @ W.T @ inv.T])
        wts = np.r_[untouched[keep], width[~lost]]
        pressure = p[start:start + len(face_area)]
        seats_p = p[start + len(face_area):].reshape(areas.shape)
        tension = seats_p.sum(1)
        moment = (seats_p[:, :, None] * radii).sum(1)
        f_off, b_off = 0, 0
        rail_bal = []
        for r_id, (gr, (_, _, _, _, nb, _, _)) in enumerate(zip(grids, rail_specs)):
            cnt = 2 * len(gr)
            f_row = pressure[f_off:f_off + cnt].reshape(len(gr), 2)
            f_off += cnt
            mask = rows_id == r_id
            which = slice(b_off, b_off + nb)
            b_off += nb
            rail_bal.append([width[mask] @ rt[mask, 0] - sum(tension[which]) + f_row.sum(),
                             width[mask] @ rt[mask, 1] - sum(moment[which, 1]) + f_row.sum(0) @ [-OFF, OFF]])
        assert np.max(abs(np.array(rail_bal))) < 1e-4, rail_bal
        # Check plate axial force balance on both covers!
        seam = wts @ st[:, 1] + sum(tension) - sum(pressure) - bare_p.sum()
        bal = max(abs(q[:, 0] * annulus(1)[0] + p[:4].reshape(2, 2).sum(1) + sum(pull) + seam))
        assert bal < 1e-3, bal
        ax_all = np.r_[axis_a[keep], axis_a[ids[~lost]]]
        sd_all = np.r_[side_a[keep], side_a[ids[~lost]]]
        wd_all = np.r_[widths[keep], widths[ids[~lost]]]
        peel = (st[:, 1] / wd_all + 6 * abs(st[:, 2]) / wd_all**2) / 1e6
        pad_lifts = -motion[4:4 + 2 * n_p].reshape(n_p, 2) * 1000
        hd_forces = p[4 + 2 * n_p:4 + n_v].reshape(n_b, 2)
        return hd_forces, dict(
            peak_peel_MPa=round(float(peel.max()), 6),
            z_minus_peel_MPa=round(float(peel[(ax_all == 1) & (sd_all == -1)].max()), 6),
            x_minus_peel_MPa=round(float(peel[(ax_all == 0) & (sd_all == -1)].max()), 6),
            max_pad_lift_mm=round(float(pad_lifts.max()), 5),
            mean_hd_bolt_N=round(float(hd_forces.mean()), 3),
            max_hd_bolt_N=round(float(hd_forces.max()), 3),
            residual_N=round(float(residual), 7),
            balance_N=round(float(bal), 7),
            work_nJ=round(float(work) * 1e9, 2),
            recovery_pm=round(float(recovery) * 1e12, 3),
        )

    # Secant calibration of hd_draw_m so unloaded (sign=0) mean bolt tension equals cfg['preload_N'].
    d0, d1 = cfg['preload_N'] * c_bolt, cfg['preload_N'] * (c_bolt + 1.5e-7)
    f0 = _solve_hd(0, d0)[0].mean()
    f1 = _solve_hd(0, d1)[0].mean()
    for _ in range(8):
        if abs(f1 - cfg['preload_N']) < 0.05:
            break
        d2 = d1 + (cfg['preload_N'] - f1) * (d1 - d0) / (f1 - f0)
        d0, f0, d1 = d1, f1, d2
        f1 = _solve_hd(0, d1)[0].mean()
    assert abs(f1 - cfg['preload_N']) < 0.5, f1
    hd_draw_cal = float(d1)

    out = {'hd_draw_um': round(hd_draw_cal * 1e6, 4)}
    for sign in (0, -1, 1):
        _, rec = _solve_hd(sign, hd_draw_cal)
        out[str(sign)] = rec
    return out


def load_inputs(stage=False):
    staged = {'tests/validation/end_clamp_seats.json': WORK / 'seats.json'}
    return {f: sha(staged[f] if stage and f in staged else f) for f in LOAD_FILES}


def study_cases(stage=False):
    ref = load('tests/validation/flange_load.json')
    idler_lands = load('tests/validation/collar_seats.json')['collar']['seats']
    end_seats_path = WORK / 'seats.json' if stage else ROOT / 'tests/validation/end_clamp_seats.json'
    end_lands = load(end_seats_path)['end_clamp']['seats']
    cases = {}
    # 1. Control (10-bolt step, matching return_load.py) at 2 mm / 12 / 64 for idler void.
    a_ctrl = assemble_end(2, ref['corner'], 'idler', 12, .65, include_end_rail=False)
    p_ctrl = flexible_end(a_ctrl, idler_lands, end_lands, 64, 96, 64)
    for sign in (-1, 1):
        cases[f'ctrl10/2/12/64/idler/{sign}/nominal'] = run_end(a_ctrl, p_ctrl, ref['centroid'], sign)
    del a_ctrl

    # 2. Primary 16-bolt mesh/patch/damage convergence & thermal corners.
    for mm, sub, bands_list in [(5, 4, [16]), (3, 8, [36]), (2, 12, [64, 100]), (1.5, 12, [64])]:
        for void_mode in VOID_MODES:
            if mm != 2 and void_mode not in ('idler', 'output'):
                continue
            a = assemble_end(mm, ref['corner'], void_mode, sub, .65, include_end_rail=True)
            for bands in bands_list:
                if bands == 100 and void_mode not in ('idler', 'output'):
                    continue
                pads = flexible_end(a, idler_lands, end_lands, bands, 96 if bands >= 64 else 48, 64 if bands >= 64 else 32)
                for sign in (-1, 1):
                    cases[f'end16/{mm}/{sub}/{bands}/{void_mode}/{sign}/nominal'] = run_end(
                        a, pads, ref['centroid'], sign, temp=0, draw_N=4000., fit=0., share=.55)
                    if mm == 2 and bands == 64:
                        cases[f'end16/{mm}/{sub}/{bands}/{void_mode}/{sign}/balanced'] = run_end(
                            a, pads, ref['centroid'], sign, temp=0, draw_N=4000., fit=0., share=.50)
                        cases[f'end16/{mm}/{sub}/{bands}/{void_mode}/{sign}/hot_proud'] = run_end(
                            a, pads, ref['centroid'], sign, temp=100, draw_N=4000. * 1.15, fit=-20e-6, share=.55)
                        cases[f'end16/{mm}/{sub}/{bands}/{void_mode}/{sign}/cold_recess'] = run_end(
                            a, pads, ref['centroid'], sign, temp=-50, draw_N=4000. * .85, fit=20e-6, share=.55)
                        for draw_kN in (4.5, 5.0):
                            cases[f'end16/{mm}/{sub}/{bands}/{void_mode}/{sign}/draw{draw_kN:.1f}'] = run_end(
                                a, pads, ref['centroid'], sign, temp=0, draw_N=draw_kN * 1000., fit=0., share=.55)
            print('cases', mm, void_mode, len(cases), flush=True)
            del a

    # 3. Negative control: discrete vertical M6 shoe hold-down bolts.
    hd_ctrl = holddown_negative_control(idler_lands, end_lands, ref)
    return dict(cases=cases, holddown_control=hd_ctrl)


def wave_field(grids, amp_m, phase):
    """56 mm cosine waviness applied simultaneously along all 3 rail pairs."""
    parts = []
    for gr in grids:
        coord = gr - (gr[0] + gr[-1]) / 2
        w = np.cos(np.pi * coord / PITCH + phase * np.pi / 4) * amp_m
        parts.append(np.repeat(w, 2))
    return np.concatenate(parts)


def draw_patterns():
    ones = np.ones(16)
    alt = np.tile([1., -1.], 8)
    return dict(low=-ones, high=ones, alternating=alt, opposite=-alt)


WAVE_CORNERS = {
    'cold_low': (-50, 'low'),
    'cold_alt': (-50, 'alternating'),
    'cold_opp': (-50, 'opposite'),
    'hot_high': (100, 'high'),
    'hot_alt': (100, 'alternating'),
    'hot_opp': (100, 'opposite'),
}


def study_wave(stage=False):
    """8-phase 56 mm waviness across all 16 bolts at +/-5 um and +/-2 um flatness,
    symmetric cold/hot scatter corners (no phase flip), and 36-element worst-case refinements.
    """
    ref = load('tests/validation/flange_load.json')
    idler_lands = load('tests/validation/collar_seats.json')['collar']['seats']
    end_seats_path = WORK / 'seats.json' if stage else ROOT / 'tests/validation/end_clamp_seats.json'
    end_lands = load(end_seats_path)['end_clamp']['seats']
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
            a = assemble_end(2, ref['corner'], void_mode, sub, .65, include_end_rail=True)
            pads = flexible_end(a, idler_lands, end_lands, 64, 96, 64)
            if sub == 12:
                trials = list(product((5, 2), draw_sets, range(8), (-1, 1), WAVE_CORNERS))
            else:
                # Refine worst-case minimum pitch (all 16 and X- end), dry fraction, bolt tension,
                # combined bolt stress and seat bearing pressure per (amp_um, draw_set).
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
                v = run_end(a, pads, ref['centroid'], sign, temp=temp, draw_N=draw_vec, fit=fit_vec, share=.55)
                key = f'{void_mode}/{sub}/{amp_um}/{dname}/{phase}/{sign}/{corner_k}'
                cases[key] = dict(
                    pitch_N=v['pitch_N'], force_N=v['force_N'],
                    peak_peel_MPa=v['peak_peel_MPa'], edge_peel_MPa=v['edge_peel_MPa'],
                    combined_MPa=v['combined_MPa'], seat_MPa=v['seat_MPa'], thread_MPa=v['thread_MPa'],
                    dry_stations=v['dry_stations'], dry_fraction=v['dry_fraction'],
                    residual_N=v['residual_N'], balance_N=v['balance_N'],
                    work_nJ=v['work_nJ'], recovery_pm=v['recovery_pm'],
                )
            print('wave', void_mode, sub, len(cases), flush=True)
            del a
    return cases


def package(name, stage=False):
    before = load_inputs(stage)
    if name == 'cases':
        body = study_cases(stage)
        out = dict(inputs=before, **body)
    elif name == 'wave':
        out = dict(inputs=before, cases=study_wave(stage))
    else:
        raise KeyError(name)
    assert load_inputs(stage) == before
    return out


if __name__ == '__main__':
    assert __debug__
    sys.path.insert(0, str(ROOT / 'builds/solver'))
    stage = '--stage' in sys.argv
    WORK.mkdir(exist_ok=True)
    targets = [a for a in sys.argv[1:] if not a.startswith('--')]
    for name in ('cases', 'wave'):
        if targets and name not in targets:
            continue
        (WORK / (name + '.json')).write_text(json.dumps(package(name, stage), indent=2, allow_nan=False) + '\n')
