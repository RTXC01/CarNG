"""Split cover ties. SI except labeled report fields."""
from math import cos, pi
import json
from transfer import ROOT, AXES, R, MODULE, H, D, S, calculate, np

J = json.loads((ROOT/'engineering/powertrain/joints.json').read_text())
REINFORCEMENT = J["reinforcement"]
CENTER = np.array(H['transfer']['center'])
DEPTH = H['transfer']['size'][1]/2
LAND = DEPTH-D['wall']


def locations(j=J):
    return CENTER[::2]+np.array([np.multiply(s,p) for s in (1,-1) for p in j['offsets']])


def fit(j=J):
    sites = locations(j)
    boss, shank, bore, head, thread = (j[k+'_radius'] for k in ('boss','shank','clear','head','thread'))
    n = j['facets']
    assert n>=12 and n%6==0
    assert 0<shank<thread<bore*cos(pi/n)<head<boss
    assert 0<j['socket_flats']<2*shank*cos(pi/6)
    assert 0<j['socket_depth']<head-shank
    assert 0<j['recess']<D['wall']-(head-shank)
    assert head+j['recess']<boss*cos(pi/n)
    assert bore<j['relief_radius']<boss-.002
    engagement = j['length']+j['recess']-DEPTH
    assert 4*shank<engagement<j['tapped_depth']-.002<LAND-.003
    gaps = np.linalg.norm(sites[:,None]-AXES,axis=2)-boss-R-MODULE
    stack = calculate()['stack_mm']/1000
    pitch = np.linalg.norm(sites[:,None]-sites,axis=2)+np.eye(len(sites))
    assert pitch.min()>2*boss+.002 and gaps.min()>stack
    return dict(sites_mm=(sites*1000).round(4).tolist(),engagement_mm=round(engagement*1000,4),
                bottom_mm=round((j['tapped_depth']-engagement)*1000,4),
                disk_gaps_mm=(gaps*1000).round(4).tolist(),
                after_stack_mm=round(float(gaps.min()-stack)*1000,4),
                tool_flats_mm=1000*j['socket_flats'])


if __name__=='__main__':
    print(fit())
