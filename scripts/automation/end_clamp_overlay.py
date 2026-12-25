"""Calibrated front elevation and 16-bolt perimeter peel / wave summary."""
from PIL import Image, ImageDraw, ImageFont
from end_clamp_layout import WORK, X_END, X_OUT, Z_LO, Z_HI, STATIONS_Z, X_BOLT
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
    label(52, 69, 'Output-end collared rail (16-bolt perimeter)', 38, white, True)

    # Calibrated orthographic mapping matching elevation camera: width=0.78 m, center=(-0.045, 0.575).
    def xy(x, z):
        return (480 + (x + 0.045) * 960 / 0.78, 482 - (z - 0.575) * 960 / 0.78)

    # Highlight the 6-bolt X- output-end rail envelope and bolt stations.
    x0, y0 = xy(X_OUT, Z_HI)
    x1, y1 = xy(X_END, Z_LO)
    pen.rectangle((x0 - 4, y0 - 4, x1 + 4, y1 + 4), outline=amber, width=3)
    for z in STATIONS_Z:
        bx, by = xy(X_BOLT, z)
        pen.ellipse((bx - 7, by - 7, bx + 7, by + 7), outline=blue, width=2)
    label(52, 165, '6 x M6 collared end rail', 22, amber, True)
    label(52, 196, '28 mm pitch  /  Z = 505.5 to 673.5 mm', 19, grey)
    pen.line([(160, 224), (160, 290), (x0 - 6, y0 + 20)], amber, 2)

    mass_g = sum(p['kg'] for p in mesh['parts'].values()) * 1000
    label(52, 748, 'Longeron gap %.1f mm   /   All 12 handles >= 5.0 mm   /   +%.1f g' %
          (mesh['longeron_clearance_mm'], mass_g), 20, white)
    pen.line((52, 804, 52 + 0.10 * 960 / 0.78, 804), white, 4)
    label(190, 792, '100 mm', 20, white)
    label(52, 892, 'Front elevation   /   All 16 collared bolts   /   Cold nominal fit', 21)

    pen.line((966, 64, 966, 917), '#394859', 2)
    label(1018, 64, 'Elastic peak peel (2 mm plate)', 31, white, True)
    label(1018, 110, '4 kN reference draw   /   60 mm missing film   /   55/45 split', 20)

    c_map = cases_bundle['cases']
    bars = [
        ('Pos  /  10-bolt step', c_map['ctrl10/2/12/64/idler/1/nominal']['peak_peel_MPa'], blue),
        ('Pos  /  16-bolt (Z- void)', c_map['end16/2/12/64/idler/1/nominal']['peak_peel_MPa'], blue),
        ('Pos  /  16-bolt (X- void)', c_map['end16/2/12/64/output/1/nominal']['peak_peel_MPa'], blue),
        ('Rev  /  10-bolt step', c_map['ctrl10/2/12/64/idler/-1/nominal']['peak_peel_MPa'], amber),
        ('Rev  /  16-bolt (X- edge)', c_map['end16/2/12/64/idler/-1/nominal']['edge_peel_MPa']['X-'], amber),
        ('Rev  /  16-bolt (Z- step)', c_map['end16/2/12/64/idler/-1/nominal']['peak_peel_MPa'], amber),
    ]
    for i, (title, val, col) in enumerate(bars):
        y = 158 + 48 * i + 18 * (i // 3)
        label(1018, y, title, 19, white)
        pen.rectangle((1288, y + 2, 1288 + val * 2.15, y + 20), col)
        label(1692, y + 10, '%.2f MPa' % val, 20, col, True, 'rm')

    # Negative control note for discrete vertical shoe hold-down bolts (2.5 kN calibrated preload).
    hd = cases_bundle['holddown_control']
    label(1018, 480, 'Discrete +/-5 mm vertical shoe bolts (2.5 kN, rejected):', 19, white, True)
    label(1018, 510, '0-load %.1f  /  Rev %.1f  /  Pos %.1f MPa (split prying)' %
          (hd['0']['peak_peel_MPa'], hd['-1']['peak_peel_MPa'], hd['1']['peak_peel_MPa']), 19, amber)

    # 16-bolt 8-phase 56 mm waviness summary at 36 elements/pitch.
    label(1018, 566, '16-bolt 56 mm wave (all 8 phases, 36 el./pitch)', 26, white, True)
    label(1018, 608, 'Flatness / Draw', 19)
    label(1385, 608, 'Min pitch N', 19, blue, True, 'ma')
    label(1530, 608, 'Hot bolt kN', 19, amber, True, 'ma')
    label(1660, 608, 'Max dry', 19, grey, True, 'ma')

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
        y = 648 + i * 42
        col_p = blue if min_p > 500 else amber
        label(1018, y, r_lbl, 20, white)
        label(1385, y, '%.1f N' % min_p, 20, col_p, True, 'ma')
        label(1530, y, '%.3f kN' % max_b, 20, amber, True, 'ma')
        label(1660, y, '%.1f%%' % max_d, 20, grey, False, 'ma')

    label(1018, 876, 'Z- step-off (104.6 MPa), reverse lift & idler tilt stay open.', 20, amber, True)
    label(1018, 906, 'No torque release or casting freeze.', 20, grey)
    return im


if __name__ == '__main__':
    diagram(WORK, *(load(WORK / (f + '.json')) for f in ('end_clamp', 'cases', 'wave'))).save(WORK / 'fit.png')
