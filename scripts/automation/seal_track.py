"""Provisional contact track on the idler's existing 2 mm seal envelopes."""
from transfer import D, S, calculate, layout

# Offset from the inboard edge of the seal and total swept lip width in metres.
# A procurement constraint, pending supplier data for wear and lip migration.
OFFSET = .00035
WIDTH = .00020


def track(land, band, shift, offset=OFFSET, width=WIDTH):
    """Local positive coordinate points outboard on each side, shift in metres."""
    lo,hi = band
    start,end = land
    assert 0<start<lo<hi and end>lo and width>0
    left,right = lo+offset-width/2,lo+offset+width/2
    # Charge all stack terms including heat except the movement replaced by
    # the explicit stroke. Also check local lip position inside its own band.
    cfg = D['rating']['manufacturing_mm']
    stack = (calculate()['stack_mm']-cfg[-1])/1000
    internal = min(left-lo,hi-right)-cfg[-2]/1000
    inner,outer = left-start-shift-stack,end+shift-right-stack
    assert min(internal,inner,outer)>0, 'Seal lip leaves band or full diameter'
    overlap = max(0,min(hi,end+shift)-max(lo,start+shift))
    def mm(x): return round(float(x)*1000,4)
    return dict(land_mm=list(map(mm,land)),band_mm=list(map(mm,band)),
                lip_mm=[mm(left),mm(right)],band_overlap_mm=mm(overlap),
                local_margin_mm=mm(internal),inner_margin_mm=mm(inner),
                outer_margin_mm=mm(outer),stack_mm=mm(stack))


def expected(stroke):
    a=list(layout(S))[1]
    band=(S['outer_station'],S['outer_station']+D['seal_width'])
    return {f'{direction}_{tag}':track((a['web'],a['end']-.001),band,side*sign*stroke)
            for direction,sign in [('fore',-1),('aft',1)]
            for tag,side in [('fore',-1),('aft',1)]}
