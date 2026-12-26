"""Calibrated open-cover elevation and ribbed-housing peel / tilt / wave summary."""
from PIL import Image, ImageDraw, ImageFont
from cover_ribs_layout import WORK, X, Z, FLAT_HALF_X, FLAT_HALF_Z, X_INNER_WALL, Z_INNER_WALL, GUSSET_X_FULL, GUSSET_Z_FULL
from collar_load import load


def diagram(directory, mesh, cases_bundle, wave_bundle):
    bg = '#101925'
    white = '#eff6fa'
    grey = '#b7c7d4'
    blue = '#82e1ed'
    amber = '#ffab61'
    im = Image.new('RGB', (1740, 980), bg)
    with Image.open(directory / 'elevation.png') as photo:
        im.paste(photo.convert('RGB').resize((960, 720)), (0, 122))
    pen = ImageDraw.Draw(im)

    def label(x, y, s, pt=22, c=grey, strong=False, anchor='la'):
        font = ImageFont.truetype('arialbd.ttf' if strong else 'arial.ttf', pt)
        pen.text((x, y), s, font=font, fill=c, anchor=anchor)

    label(52, 24, 'STRATOS    /    03      +      TRANSFER CASE', 22, amber, True)
    label(52, 69, 'Integral internal cover ribs & lower-corner gusset', 36, white, True)

    # Calibrated orthographic mapping matching elevation camera: width=0.74 m, center=(X-0.015, Z-0.005).
    cx0, cz0 = X - 0.015, Z - 0.005
    scale = 960.0 / 0.74

    def xy(wx, wz):
        return (480.0 + (wx - cx0) * scale, 482.0 - (wz - cz0) * scale)

    # Highlight the internal rib truss span and lower-left corner gusset.
    rx0, ry0 = xy(X - FLAT_HALF_X, Z + FLAT_HALF_Z)
    rx1, ry1 = xy(X + FLAT_HALF_X, Z - FLAT_HALF_Z)
    pen.rectangle((rx0 - 3, ry0 - 3, rx1 + 3, ry1 + 3), outline=blue, width=2)
    label(52, 148, '34-bar 6 x 16 mm internal rib grid (both covers)', 21, blue, True)
    label(52, 178, '6.0 mm axial gear clearance  /  flush on inner wall', 18, grey)
    pen.line([(210, 206), (210, 250), (rx0 + 40, ry0 - 3)], blue, 2)

    gx0, gy0 = xy(X_INNER_WALL, GUSSET_Z_FULL)
    gx1, gy1 = xy(GUSSET_X_FULL, Z_INNER_WALL)
    pen.rectangle((gx0 - 6, gy0 - 6, gx1 + 6, gy1 + 6), outline=amber, width=3)
    label(52, 712, '+6 mm inward lower-left corner gusset', 20, amber, True)
    label(52, 738, '9.07 mm output-gear clearance  /  10.3 mm bond', 18, grey)
    pen.line([(gx0 + 18, 708), (gx0 + 18, gy1 + 6)], amber, 2)

    mass_g = sum(p['kg'] for p in mesh['parts'].values()) * 1000.0
    gc = mesh['gear_clearance']
    label(52, 776, '96-phase gear gap: %.2f / %.2f mm   /   25-part packs clear   /   +%.0f g' %
          (gc['rib_min_3d_mm'], gc['gusset_min_3d_mm'], mass_g), 19, white)
    pen.line((52, 824, 52 + 0.10 * scale, 824), white, 4)
    label(194, 812, '100 mm', 20, white)
    label(52, 892, 'Open aft cover elevation   /   All 16 collared bolts   /   Cold nominal fit', 20)

    pen.line((966, 64, 966, 917), '#394859', 2)
    label(1018, 64, 'Coupled 16-bolt peel & idler tilt (2 mm)', 30, white, True)
    label(1018, 108, '4 kN reference draw   /   60 mm missing idler film   /   55/45 split', 19)

    c_map = cases_bundle['cases']
    ctrl_p = c_map['ctrl_end16/2/12/64/idler/1/nominal']
    ctrl_r = c_map['ctrl_end16/2/12/64/idler/-1/nominal']
    rib_p = c_map['ribbed16/2/12/64/idler/1/nominal']
    rib_r = c_map['ribbed16/2/12/64/idler/-1/nominal']
    unc_r = c_map['uncoupled/2/12/64/idler/-1/nominal']
    xvo_r = c_map['ribbed16/2/12/64/output/-1/nominal']

    bars = [
        ('Pos  /  Unribbed 16-bolt', ctrl_p['peak_peel_MPa'], blue),
        ('Pos  /  Ribbed + gusset', rib_p['peak_peel_MPa'], blue),
        ('Rev  /  Unribbed 16-bolt', ctrl_r['peak_peel_MPa'], amber),
        ('Rev  /  Ribbed + gusset', rib_r['peak_peel_MPa'], amber),
        ('Rev  /  X- void (60 mm)', xvo_r['peak_peel_MPa'], amber),
        ('Rev  /  Uncoupled lower', unc_r['peak_peel_MPa'], '#e07b53'),
    ]
    for i, (title, val, col) in enumerate(bars):
        y = 152 + 44 * i + 14 * (i // 2)
        label(1018, y, title, 19, white)
        pen.rectangle((1288, y + 2, 1288 + val * 2.55, y + 20), col)
        label(1692, y + 10, '%.2f MPa' % val, 20, col, True, 'rm')

    # Fore idler tilt & reverse pad lift comparison
    label(1018, 456, 'Fore idler tilt & reverse shoe lift', 24, white, True)
    label(1018, 492, 'Fore idler tilt:  %.2f -> %.2f mrad (-%.0f%%)   |   Uncoupled: %.2f mrad' % (
        ctrl_r['tilt_mrad'][0][1], rib_r['tilt_mrad'][0][1],
        100.0 * (1.0 - rib_r['tilt_mrad'][0][1] / ctrl_r['tilt_mrad'][0][1]),
        unc_r['tilt_mrad'][0][1]), 18, blue)
    label(1018, 522, 'Reverse pad lift: %.3f -> %.3f mm (-%.0f%%)   |   Fore output (pos): %.2f -> %.2f mrad' % (
        max(ctrl_r['seat_lift_mm']), max(rib_r['seat_lift_mm']),
        100.0 * (1.0 - max(rib_r['seat_lift_mm']) / max(ctrl_r['seat_lift_mm'])),
        ctrl_p['tilt_mrad'][0][2], rib_p['tilt_mrad'][0][2]), 18, amber)

    # 16-bolt 8-phase 56 mm waviness summary on ribbed housing at 36 elements/pitch.
    label(1018, 574, 'Ribbed 16-bolt 56 mm wave (8 phases, 36 el./pitch)', 24, white, True)
    label(1018, 614, 'Flatness / Draw', 19)
    label(1385, 614, 'Min pitch N', 19, blue, True, 'ma')
    label(1530, 614, 'Hot bolt kN', 19, amber, True, 'ma')
    label(1660, 614, 'Max dry', 19, grey, True, 'ma')

    w_map = wave_bundle['cases']
    rows = [
        ('\u00b15 \u00b5m  /  4.5 kN all', 5, 'u4.5'),
        ('\u00b15 \u00b5m  /  5.0 ctr', 5, 'c5.0'),
        ('\u00b15 \u00b5m  /  5.0 kN all', 5, 'u5.0'),
        ('\u00b12 \u00b5m  /  4.5 kN all', 2, 'u4.5'),
        ('\u00b12 \u00b5m  /  5.0 kN all', 2, 'u5.0'),
    ]
    for i, (r_lbl, amp, dname) in enumerate(rows):
        sub36 = [v for k, v in w_map.items() if f'/36/{amp}/{dname}/' in k]
        min_p = min(min(v['pitch_N']) for v in sub36)
        max_b = max(max(v['force_N']) for v in sub36) / 1000.0
        max_d = max(v['dry_fraction'] for v in sub36) * 100.0
        y = 652 + i * 40
        col_p = blue if min_p > 500 else amber
        label(1018, y, r_lbl, 19, white)
        label(1385, y, '%.1f N' % min_p, 19, col_p, True, 'ma')
        label(1530, y, '%.3f kN' % max_b, 19, amber, True, 'ma')
        label(1660, y, '%.1f%%' % max_d, 19, grey, False, 'ma')

    label(1018, 868, 'Tilt (~2.0 mrad > 0.5 ref), lift (~0.22 mm) & sealing stay open.', 19, amber, True)
    label(1018, 898, 'Out of mass ledger pending Phase 03 freeze. No torque release.', 19, grey)
    return im


if __name__ == '__main__':
    diagram(WORK, *(load(WORK / (f + '.json')) for f in ('cover_ribs', 'cases', 'wave'))).save(WORK / 'fit.png')
