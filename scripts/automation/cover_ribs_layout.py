"""World datums, internal rib truss geometry, lower-corner gusset bounds, and input provenance."""
import json
from hashlib import sha256
from end_clamp_layout import (ROOT, F, C_CFG, E_CFG, DEP, PITCH, HEIGHT, X, Y, Z,
                              COUNT, Z_LO, Z_HI, X_END, STATIONS_Z, np)
from return_layout import A as RET_A, B as RET_B, H as FILM_H, BREAK as FILM_BREAK, D as RET_CFG
from transfer import H, AXES, S, D as DRIVE_D
from joints import J, REINFORCEMENT as R, locations, CENTER, DEPTH

CR_CFG = json.loads((ROOT / 'engineering/powertrain/cover_ribs.json').read_bytes())
WORK = ROOT / 'builds/cover_ribs'

RIB_W = float(CR_CFG['rib_width'])
RIB_H = float(CR_CFG['rib_height'])
RIB_BEVEL = float(CR_CFG['rib_bevel'])
B_EFF = float(CR_CFG['effective_flange_width'])
B_NARROW = float(CR_CFG['narrow_flange_width'])
WALL_INNER_Y = DEPTH - DRIVE_D['wall']          # 0.054 m from Y0
RIB_TIP_Y = WALL_INNER_Y - RIB_H                # 0.038 m from Y0 (6.0 mm clear of 32 mm gear half-face)
GEAR_HALF_FACE = S['face'] / 2.0                # 0.032 m

GUSSET_T = float(CR_CFG['corner_gusset_thick'])
GUSSET_DEP = float(CR_CFG['corner_gusset_depth'])
GUSSET_BEVEL = float(CR_CFG['corner_gusset_bevel'])
GUSSET_X_TAPER = float(CR_CFG['corner_x_taper'])
GUSSET_Z_TAPER = float(CR_CFG['corner_z_taper'])
INNER_R = float(CR_CFG['corner_inner_radius'])

# Case flat inner bounds (relative to CENTER = (-0.031, 2.170, 0.5975)):
# Outer flat bounds X in [-0.288, +0.226], Z in [0.503, 0.692] (corner inset = 0.043 m).
# Inner flat wall spans X_local in [-0.257, +0.257], Z_local in [-0.0945, +0.0945]
# (inner wall perimeter at X_w = -0.325, Z_w = 0.466, corner center (-0.288, 0.503), R_inner = 0.037).
CORNER_INSET = 0.043
FLAT_HALF_X = H['transfer']['size'][0] / 2.0 - CORNER_INSET   # 0.257 m
FLAT_HALF_Z = H['transfer']['size'][2] / 2.0 - CORNER_INSET   # 0.0945 m
X_INNER_WALL = X - H['transfer']['size'][0] / 2.0 + DRIVE_D['wall']   # -0.325 m
Z_INNER_WALL = Z - H['transfer']['size'][2] / 2.0 + DRIVE_D['wall']   # +0.466 m
CORNER_CX = X - FLAT_HALF_X                                           # -0.288 m
CORNER_CZ = Z - FLAT_HALF_Z                                           # +0.503 m

# Lower-left internal corner gusset bounds in world XZ:
# Spans continuously from Z- (X_world = RET_A = -0.264 m, tapering over 8 mm to -0.256 m
# inside the stepped-return plateau) around the R_inner = 37 mm lower-left corner
# up X- past Z_LO = 0.5055 m (full thickness to Z_LO, tapering over 8 mm to Z_LO + 8 mm).
GUSSET_X_FULL = RET_A                                # -0.264 m (seamless handoff to stepped return)
GUSSET_X_END = RET_A + GUSSET_X_TAPER                # -0.256 m
GUSSET_Z_FULL = Z_LO                                 # +0.5055 m (seamless handoff to X- end rail)
GUSSET_Z_END = Z_LO + GUSSET_Z_TAPER                 # +0.5135 m

R_IDLER_ANCHOR = float(CR_CFG['idler_anchor_radius'])
R_OUTER_ANCHOR = float(CR_CFG['outer_anchor_radius'])
R_IDLER_FOOT = float(S['idler_flare']['foot_radius'])
R_OUTER_FOOT = float(R['outer_flare']['foot_radius'])
R_TIE = float(J['boss_radius'])

# Dimensional chain invariants.
assert abs(RIB_W - DRIVE_D['wall']) < 1e-10, 'Rib width must match 6 mm casting wall rule'
assert WALL_INNER_Y - RIB_H - GEAR_HALF_FACE >= CR_CFG['min_gear_axial_clearance']
assert 0 < R_IDLER_ANCHOR < R_IDLER_FOOT
assert 0 < R_OUTER_ANCHOR < R_OUTER_FOOT
assert abs(INNER_R - (CORNER_INSET - DRIVE_D['wall'])) < 1e-10
assert abs(GUSSET_DEP - RET_CFG['depth']) < 1e-10
assert GUSSET_X_FULL < GUSSET_X_END < RET_B
assert CORNER_CZ < GUSSET_Z_FULL < GUSSET_Z_END < Z_HI


def rib_segments():
    """Return the 34 symmetric internal rib centerlines in case-local (x, z) metres.
    Every carrier-attached rib anchors inside the rigid carrier foot radius
    (matching the sloped cast carrier cone junction) and terminates cleanly into
    the flush perimeter box chords (Z = +/-91.5 mm, X = -254.0 mm) or tie posts.
    """
    ties = locations() - CENTER[::2]
    t1, t2, t3, t4, t5, t6, t7, t8 = [tuple(map(float, p)) for p in ties]
    in_c = tuple(map(float, AXES[0] - CENTER[::2]))    # (+0.186, +0.0245)
    out_c = tuple(map(float, AXES[2] - CENTER[::2]))   # (-0.186, -0.0245)
    ri = R_IDLER_ANCHOR
    ro = R_OUTER_ANCHOR
    # Flush outer chord centerlines: outer face lies exactly on +/-FLAT_HALF_Z and -FLAT_HALF_X.
    cz = FLAT_HALF_Z - RIB_W / 2.0                     # 0.0915 m
    cx = -(FLAT_HALF_X - RIB_W / 2.0)                  # -0.2540 m

    segs = [
        # 1. Idler boss (0, 0) vertical & fanned struts directly to Z+ / Z- collared idler rails.
        ((0.0, ri), (0.0, cz)),
        ((0.0, -ri), (0.0, -cz)),
        ((-0.036, 0.070), (-0.056, cz)),
        ((0.036, 0.070), (0.056, cz)),
        ((-0.036, -0.070), (-0.056, -cz)),
        ((0.036, -0.070), (0.056, -cz)),
    ]
    # 2. Idler boss radial struts to the 4 flanking internal M8 tie posts (t2, t3, t6, t7).
    for tx, tz in (t2, t3, t6, t7):
        ang = float(np.arctan2(tz, tx))
        segs.append(((ri * float(np.cos(ang)), ri * float(np.sin(ang))), (tx, tz)))

    # 3. Carrier-to-carrier triple bridge ribs (idler <-> output and idler <-> input).
    for bx, bz in (out_c, in_c):
        u = np.array([bx, bz], float)
        u /= np.linalg.norm(u)
        n = np.array([-u[1], u[0]])
        segs.append((tuple(map(float, ri * u)), tuple(map(float, np.array([bx, bz]) - ro * u))))
        for s in (-1.0, 1.0):
            p0 = ri * (0.85 * u + 0.52 * s * n)
            p1 = np.array([bx, bz]) + ro * (-0.85 * u + 0.52 * s * n)
            segs.append((tuple(map(float, p0)), tuple(map(float, p1))))

    # 4. Output boss (-0.186, -0.0245) radial struts to X- rail, Z- return, Z+ chord, and ties t5, t6, t8.
    ox, oz = out_c
    segs += [
        ((ox - ro, oz), (cx, oz)),
        ((ox - 0.055, oz + 0.033), (cx, 0.045)),
        ((ox - 0.055, oz - 0.033), (cx, -0.082)),
        ((ox, oz - ro), (ox, -cz)),
        ((ox - 0.038, oz - 0.052), (-0.240, -cz)),
        ((ox + 0.044, oz - 0.047), t6),
        ((ox, oz + ro), (ox, cz)),
        ((ox - 0.036, oz + 0.054), t5),
        ((ox + 0.038, oz + 0.052), t8),
    ]

    # 5. Flush perimeter stiffening box chords linking rails, corners and tie posts.
    segs += [
        ((cx, -cz), (t6[0], -cz)),
        ((t6[0], -cz), (t3[0], -cz)),
        ((t3[0], -cz), t1),
        ((cx, cz), (t8[0], cz)),
        ((t8[0], cz), (t2[0], cz)),
        ((cx, -cz), (cx, cz)),
    ]

    # 6. Input boss (+0.186, +0.0245) struts to ties t1, t2, t4.
    ix, iz = in_c
    for tx, tz in (t1, t2, t4):
        ang = float(np.arctan2(tz - iz, tx - ix))
        segs.append(((ix + ro * float(np.cos(ang)), iz + ro * float(np.sin(ang))), (tx, tz)))

    assert len(segs) == 34
    return segs


def inputs():
    """Digest the actual builder, dimensional chain and service probes."""
    paths = ['engineering/hardpoints.json', 'engineering/vehicle_spec.json']
    paths += ['engineering/powertrain/' + name + '.json' for name in
              ('transfer', 'saddle', 'joints', 'flange', 'collar', 'return', 'end_clamp', 'cover_ribs')]
    paths += ['scripts/blender/' + name + '.py' for name in
              ('saddle', 'saddle_views', 'flange', 'flange_service', 'lower_return',
               'end_clamp', 'cover_ribs', 'transfer_check')]
    paths += ['scripts/automation/' + name + '.py' for name in
              ('cover_ribs_layout', 'end_clamp_layout', 'return_layout', 'saddle_layout',
               'flange_layout', 'collar_motion', 'withdrawal', 'joints', 'transfer')]
    return {f: sha256((ROOT / f).read_bytes().replace(b'\r\n', b'\n')).hexdigest()
            for f in paths}
