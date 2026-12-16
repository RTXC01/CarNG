"""Shared mechanical checks for the live Blender measurements and saved evidence."""

def shaft_margins(j,shaft):
    # All CAD dimensions are metres. The sweep records joint centre distances in mm.
    low=shaft['shortest']['length_mm']
    high=shaft['longest']['length_mm']
    assert 0<low<=shaft['ride']['length_mm']<=high
    assert 0<j['slip_min']<j['slip_max']
    assert min(j['travel_allowance'],j['angle_allowance_deg'])>=0
    peak=max(shaft['max_transfer']['transfer_deg'],shaft['max_pinion']['pinion_deg'])
    margins=dict(angle_margin_deg=round(j['working_deg']-j['angle_allowance_deg']-peak,3),
                 compression_mm=round(low-1000*(j['slip_min']+j['travel_allowance']),3),
                 extension_mm=round(1000*(j['slip_max']-j['travel_allowance'])-high,3))
    assert min(margins.values())>0,margins
    return margins

def name(base,index):
    return base if not index else f'{base}.{index:03d}'

# Explicit sided contacts. A swapped left/right interface must also be rejected.
SUPPORTS={}
FLUIDS={'Fuel feed':{'engine','Cell can'}}
FACES=[('transfer','CV register',1),('CV register.001','Final drive',1)]
for side in range(2):
    def part(base): return name(base,side)
    def pair(base): return {name(base,2*side+i) for i in range(2)}
    rail=part('Main longeron')
    SUPPORTS[part('Cell bracket')]={part('Cell saddle'),rail}
    SUPPORTS[part('Rear torque stay')]={'engine',rail}
    SUPPORTS[part('Roof V')]={part('Occupant cell'),'Bulkhead.003','Bulkhead.004'}
    SUPPORTS[part('Tail post')]={part('Rear stay'),rail}
    SUPPORTS[part('Diff strut')]={rail,'Diff tie','Diff tie.001'}
    SUPPORTS[part('Engine bearer')]={rail,'engine'}
    SUPPORTS[part('Service shoe')]={part('Cassette bracket')}|pair('Service bolt')
    SUPPORTS[part('Axle upper ear')]={part('Upper link'),'Axle housing'}
    for bolt in pair('Cell stud'):
        SUPPORTS[bolt]={part('Cell strap'),part('Cell saddle')}
    # Four differential feet, with the offset casing closer to the right rail.
    SUPPORTS[name('Diff foot',2*side)]={'front_diff','Diff strut'}
    SUPPORTS[name('Diff foot',2*side+1)]={'front_diff',part('Diff tie')}
    for end,arm in enumerate(('lower A arm','Box trailing arm')):
        i=2*side+end
        SUPPORTS[name('Lower shock saddle',i)]={part(arm),name('Piston',2*i),name('Piston',2*i+1)}
    FLUIDS[part('Cooling run')]={'engine','radiator'}|pair('Line ferrule')
    for ferrule in pair('Line ferrule'):
        FLUIDS[ferrule]={part('Cooling run')}
    FACES.append((part('Service shoe'),'transfer',2))

def verify_architecture(arch):
    for field,requirements in [('connections',SUPPORTS),('fluid_contacts',FLUIDS)]:
        actual=arch[field]
        assert set(actual)==set(requirements),(field,set(actual)^set(requirements))
        for obj,mates in requirements.items():
            hits=set(actual[obj])
            assert mates<=hits,(obj,'missing',mates-hits)
            if field=='fluid_contacts':
                assert hits==mates,(obj,'unintended',hits-mates)
    gaps=arch['face_offsets_mm']
    assert set(gaps)=={a+' / '+b for a,b,axis in FACES}
    assert all(abs(offset)<.01 for offset in gaps.values())
    lines=arch['fluid_gaps']
    assert set(lines)=={'Cooling run','Cooling run.001','Fuel feed'}
    assert all(m['mm']>10 for m in lines.values())
