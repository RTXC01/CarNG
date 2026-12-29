"""Build the Stratos body kit in BeamNG local axes. Run after blender/body_parts.py."""
import argparse
import json
import math
import random
import shutil
from itertools import combinations
from pathlib import Path

from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[2]
MOD = ROOT / 'mod/vehicles/stratos'
DEPLOY = Path.home() / 'AppData/Local/BeamNG/BeamNG.drive/current/mods/unpacked/stratos/vehicles/stratos'


def read(name):
    return json.loads((MOD / name).read_text())


def part(slot, name):
    return dict(information=dict(name=name, authors='Project Stratos', value=1000),
                slotType=slot, flexbodies=[['mesh', '[group]:', 'nonFlexMaterials']])


def fracture():
    """Branching radial cracks with interrupted circumferential fractures."""
    rng = random.Random(26)
    im = Image.new('RGBA', (2048, 1024), (92, 122, 136, 34))
    draw = ImageDraw.Draw(im)
    for x, y, scale in [(644, 565, 1), (1652, 300, .53)]:
        rays = []
        for i in range(31):
            a = (i+rng.random())*math.tau/31
            n_steps = rng.randrange(6, 26)
            pts = [(x,y)]
            for k in range(1, n_steps):
                r = 51*scale*k
                a += rng.uniform(-.067,.067)
                u,v = x+r*math.cos(a), y+r*math.sin(a)
                pts.append((u,v))
                if rng.random()<.54:
                    b = a+rng.uniform(-1,1)
                    draw.line([(u,v),(u+79*math.cos(b),v+79*math.sin(b))], (181,217,225,164), 2)
            rays.append(pts)
            draw.line(pts, (218,236,241,222), 3)
        for i, ray in enumerate(rays):
            prev = rays[i-1]
            for k in range(1, min(10, len(ray), len(prev)-1)):
                if rng.random() < 1.2/k:
                    draw.line([ray[k], prev[k+rng.randrange(2)]], (208,225,230,210), 3)
    return im.resize((1024,512), Image.Resampling.LANCZOS)


class Panel:
    """Triangulated skins with a recessed spine. Only the mounts cross parts."""
    def __init__(self, key, label, mass, meshes, drag, sign=1):
        self.key = 'bp_' + key
        self.group = 'stratos_' + self.key
        self.data = part(self.group, label)
        self.data['flexbodies'].extend([['stratos_'+m,[self.group]] for m in meshes])
        self.mass, self.sign = mass, sign
        self.points, self.links, self.faces = [], {}, []
        self.drag = drag
        self.glass = set()
        self.inner = set()
        self.mounts = []

    def node(self, p):
        x,y,z = p
        self.points.append((self.sign*x,y,z))
        return len(self.points)-1

    def name(self,i):
        return f'{self.key}_{i}'

    def link(self, a, b, pane=None):
        pair = tuple(sorted((a,b)))
        if pane or pair not in self.links:
            self.links[pair] = pane

    def skin(self, rows, normal, pane=None):
        """Rows may reuse vertex indices along bonded glass seams."""
        ids = [[p if isinstance(p,int) else self.node(p) for p in row] for row in rows]
        for upper, lower in zip(ids,ids[1:]):
            for j in range(len(upper)-1):
                a,b,c,d = upper[j],upper[j+1],lower[j+1],lower[j]
                for x,y in combinations([a,b,c,d],2):
                    self.link(x,y,pane)
                for tri in [(a,b,c),(a,c,d)]:
                    p,q,r = [self.points[k] for k in tri]
                    u,v = [tuple(y-x for x,y in zip(p,t)) for t in (q,r)]
                    cross = [u[i-2]*v[i-1]-u[i-1]*v[i-2] for i in range(3)]
                    direction = (normal[0]*self.sign,*normal[1:])
                    if sum(x*y for x,y in zip(cross,direction)) < 0:
                        tri = tri[::-1]
                    self.faces.append(tri)
        if pane:
            self.glass.update(i for row in ids for i in row)
            group = 'bp_crack_' + pane
            self.data['flexbodies'].append(['stratos_bp_'+pane,[self.group],[],dict(
                deformGroup=group, deformMaterialBase='stratos_glass_laminated',
                deformMaterialDamaged='stratos_bp_fracture',
                deformSound='event:>Destruction>Vehicle>Glass>impact_glass_windscreen_01',
                deformVolume=.65, materialOverride=[['stratos_glass_laminated','stratos_int_clear_glass']])])
        return ids

    def brace(self,*points):
        outer = range(len(self.points))
        for p in points:
            self.inner.add(self.node(p))
        for a,b in combinations(sorted(self.inner),2):
            self.link(a,b)
        for i in outer:
            for j in sorted(self.inner,key=lambda k:math.dist(self.points[i],self.points[k]))[:2]:
                self.link(i,j)

    def mount(self,label,ids,anchors,strength=11500):
        for i in ids:
            for a in anchors.split():
                self.mounts.append([self.name(i),a,dict(breakGroup=self.key+'_'+label,
                                                        beamStrength=strength,beamDeform=round(.67*strength))])

    def build(self):
        weight = round(self.mass/len(self.points),6)
        scale = min(1,weight/2.5)
        nodes = [['id','posX','posY','posZ'],dict(group=self.group,selfCollision=False,
                  collision=True,frictionCoef=.55,nodeWeight=weight,nodeMaterial='|NM_METAL')]
        for i,p in enumerate(self.points):
            opts = {}
            # Keep seam nodes out of adjacent skins. The hood centerline,
            # bar faces and broad side skins can contact the vehicle on release.
            if i in self.inner:
                opts['collision'] = self.key.startswith('bp_bar')
            elif (self.key.startswith('bp_bar') or
                  (self.key=='bp_hood' and i in (1,4,7,10)) or
                  (self.key.startswith('bp_door') and i in (1,4,10,15)) or
                  (self.key.startswith('bp_fender') and i in (0,1,2,3,6,7,8)) or
                  (self.key.startswith('bp_bed') and i in (1,2,3,4,5,8,9,10,11,12))):
                opts['selfCollision'] = True
            if i in self.glass:
                opts['nodeMaterial'] = '|NM_GLASS'
            nodes.append([self.name(i),*p]+([opts] if opts else []))
        nodes.append({'group':''})
        skin_deform = 13500 if self.key.startswith('bp_bed') else 7400
        beams = [['id1:','id2:'],dict(beamSpring=round(410000*scale),beamDamp=round(45*scale),beamDeform=skin_deform,
                                      beamStrength=35000,dampCutoffHz=400)]
        for (i,j), pane in self.links.items():
            opts = [dict(deformGroup='bp_crack_'+pane, deformationTriggerRatio=.018,
                         beamDeform=3300,beamStrength=17000)] if pane else []
            beams.append([self.name(i),self.name(j),*opts])
        beams += [dict(beamSpring=round(650000*scale),beamDamp=round(55*scale)),*self.mounts,{'dampCutoffHz':''}]
        tris = [['id1:','id2:','id3:'],dict(group=self.group,dragCoef=self.drag)]
        tris += [[self.name(i) for i in tri] for tri in self.faces]
        self.data.update(nodes=nodes,beams=beams,triangles=tris+[{'group':''}])
        return self.data


def panels():
    hood = Panel('hood','Carbon extractor hood',24,['hood','hood_extractor','hood_hardware'],8)
    hood.skin([[(-w,y,z),(0,y-.044,z+.031),(w,y,z)] for w,y,z in
               [(.56,-2.30,1.20),(.72,-1.89,1.38),(.76,-1.53,1.44),(.78,-1.21,1.46)]],(0,0,1))
    hood.brace((0,-2.08,1.10), (0,-1.37,1.23))
    hood.mount('pins',[0,2],'f0l f0r',6500)
    hood.mount('hingeL',[11,8],'c2l fs2l f2l',14500)
    hood.mount('hingeR',[9,6],'c2r fs2r f2r',14500)
    yield hood
    for axle,y,corners,center,mass,meshes,roots in [
        ('F',-2.47,((.79,-2.31,.84),(.86,-2.27,.96)),((.45,-2.44,.76),(.355,-2.46,1.067)),44,['bumper_F','grille'],['f0','f1','fx1']),
        ('R',2.62,((.91,2.46,.90),(.91,2.46,.97)),((.38,2.57,.81),(.41,2.59,1.04)),27,['bp_rearbar'],['f12','f12b','f11'])]:
        sign = -1 if axle=='F' else 1
        p = Panel('bar'+axle,axle+' recovery bar',mass,meshes,32)
        def reflect(pt):
            return (-pt[0],*pt[1:])
        p.skin([[reflect(c),reflect(m),m,c] for c,m in zip(corners,center)],(0,sign,0))
        p.brace((-.5,y-sign*.31,.91),(.5,y-sign*.31,.91))
        for s,ids in [('l',[2,6,9]),('r',[1,5,8])]:
            p.mount(s,ids,' '.join(a+s for a in roots),19500)
        yield p
    for side,sign in [('L',1),('R',-1)]:
        s = side.lower()
        def names(words):
            return [n+side for n in words.split()]
        def anchors(words):
            return ' '.join(n+s for n in words.split())
        p = Panel('fender'+side,'Front fender '+side,19.5,names(
            'fender_F eyebrow_F wheeltub_F bp_vent_ bp_returns_ front_fascia_ headlight_ headlight_glass_'),14,sign)
        p.skin([[(.74,-2.33,.96),(1.095,-1.99,1.21),(1.12,-1.58,1.29),(1.09,-1.19,1.17),(.995,-.95,.68)],
                [(.82,-2.26,1.27),(1.08,-1.99,1.39),(1.11,-1.58,1.43),(1.07,-1.19,1.43),(.99,-.95,1.37)],
                [(.56,-2.27,1.22),(.70,-1.99,1.35),(.77,-1.58,1.45),(.81,-1.19,1.46),(.85,-1.02,1.42)]],(1,0,1))
        p.brace((.65,-2.14,1.04),(.79,-1.43,1.28),(.79,-1.01,1.05))
        p.mount('nose',[0,15],anchors('f0 f1 fls1'),7900)
        p.mount('tower',[12,16],anchors('fs1 fs2 f2'),9100)
        p.mount('cowl',[4,14,17],anchors('c1 c2'),8400)
        yield p
        p = Panel('bed'+side,'Rear quarter '+side,31.5,names(
            'bedside_ bed_liner_ eyebrow_R wheeltub_R bp_scoop_ rear_cap_ taillight_ taillight_glass_'),12,sign)
        p.skin([[(.91,.37,.87),(.98,.86,.72),(1.1,1.21,1.27),(1.12,1.61,1.35),(1.1,2.0,1.24),(1.04,2.3,.86),(.79,2.55,.97)],
                [(.95,.37,1.39),(1.05,.86,1.42),(1.11,1.21,1.44),(1.13,1.61,1.45),(1.12,2.,1.45),(1.08,2.3,1.44),(.84,2.55,1.44)],
                [(.81,.37,1.51),(.76,.86,1.51),(.72,1.21,1.48),(.71,1.61,1.48),(.72,2.,1.48),(.71,2.3,1.48),(.68,2.55,1.47)]],(1,0,1))
        p.brace((.74,.65,1.12),(.75,1.56,1.30),(.72,2.36,1.10))
        p.mount('pillar',[0,14,21],anchors('c5 c6 f8'),9200)
        p.mount('tower',[17,22],anchors('rs_top f10 rs1'),9200)
        p.mount('tail',[6,20,23],anchors('f12 f12b f11'),9200)
        yield p
        p = Panel('door'+side,'Complete door '+side,25,names(
            'door_ door_handle_ mirror_ bp_moving_belt_ bp_moving_seal_ int_doorcard_ int_mirror_glass_'),16,sign)
        p.skin([[(.97,-.89,.78),(.89,-.30,.84),(.89,.16,.87)],
                [(1.01,-.84,1.23),(.97,-.30,1.22),(1.01,.20,1.23)],
                [(.85,-.87,1.39),(.85,-.30,1.42),(.82,.23,1.47)]],(1,0,0))
        p.skin([[6,7,8],[(.74,-.61,1.68),(.68,-.30,1.83),(.67,.16,1.83)]],(1,0,0),'doorglass_'+side)
        p.brace((.78,-.84,1.23),(.78,.20,1.23),(.76,-.28,.92))
        wing = p.node((1.14,-.73,1.43))
        for anchor in (3,6,7,9,12):
            p.link(wing,anchor)
        p.mount('lower',[0,14],anchors('c1 f4 c2'),10900)
        p.mount('upper',[3,12],anchors('c1 c2 c3'),10900)
        p.mount('latch',[5,13],anchors('c5 c6 f8'),7800)
        mirrors = read('stratos_interior.jbeam')['stratos_door_trim']['mirrors']
        mirror = mirrors[1 if sign==1 else 2]
        # Maintain the factory cockpit aim using a door-local +X,+Y basis.
        mirror[1:4] = [p.name(i) for i in ([12,3,13] if sign==1 else [3,12,5])]
        origin = p.points[12 if sign==1 else 3]
        mirror[4]['refBaseTranslation'] = dict(zip('xyz',[round(a-b,4) for a,b in
                                                zip((sign*1.081,-.639,1.44),origin)]))
        p.data['mirrors'] = [mirrors[0],mirror]
        yield p

    p = Panel('cab','Roof, fixed glass and cowl',38,
              ['roof','roof_duct','lightbar_F','lightbar_R','windshield_seal','cowl_panel']+
              [n+s for s in 'LR' for n in ('sail_','cant_rail_','bp_fixed_belt_','bp_fixed_seal_')],10)
    p.skin([[(-.80,-1.02,1.46),(0,-1.23,1.48),(.80,-1.02,1.46)],
            [(-.69,-.64,1.69),(0,-.84,1.72),(.69,-.64,1.69)],
            [(-.635,-.43,1.89),(0,-.50,1.86),(.635,-.43,1.89)]],(0,-1,1),'windshield')
    p.skin([[6,7,8],[(-.61,0,1.90),(0,.13,2.04),(.61,0,1.90)],
            [(-.61,.43,1.86),(0,.48,1.91),(.61,.43,1.86)]],(0,0,1))
    p.skin([[12,13,14],[(-.72,.39,1.47),(0,.40,1.46),(.72,.39,1.47)]],(0,1,0),'backlight')
    for s,k in [('L',1),('R',-1)]:
        p.skin([[(k*.81,.25,1.49),(k*.74,.60,1.60)],
                [(k*.66,.18,1.83),(k*.68,.40,1.77)]],(k,0,0),'quarterglass_'+s)
    p.brace((-.47,-.15,1.65),(.47,-.15,1.65),(0,.24,1.63))
    for s,indices in [('l',[2,8,11,14,17,18,19]),('r',[0,6,9,12,15,22,23])]:
        p.mount(s,indices,' '.join('c'+str(i)+s for i in (2,4,5)), 45000)
    yield p


def files():
    base = read('stratos_mechanical.jbeam')['stratos_ballast_body_mech']
    body = part('stratos_ballast','Prerunner body and spare carrier')
    keep = ('bal_int_', 'bal_spare_')
    body['nodes'] = [dict(group='stratos_payload') if isinstance(r,dict) and r.get('group') else r
                     for r in base['nodes'] if not isinstance(r,list) or r[0]=='id' or r[0].startswith(keep)]
    body['beams'] = [r for r in base['beams'] if not isinstance(r,list) or
                     all(not a.startswith('bal_') or a.startswith(keep) for a in r[:2])]
    body['flexbodies'].append(['stratos_mech_spares',['stratos_frame','stratos_payload']])
    for m in ['bp_rack','spare_restraints','skidplate_F']+[n+s for s in 'LR'
              for n in ['door_hinges_','door_striker_','rocker_']]:
        body['flexbodies'].append(['stratos_'+m,['stratos_frame']])
    body['slots2'] = [['name','allowTypes','denyTypes','default','description']]
    pc = read('interior_preview.pc')
    pc['parts'].update(stratos_ballast='stratos_body',stratos_mod='',stratos_door_trim='')
    parts = {'stratos_body':body}
    for panel in panels():
        key = panel.group
        parts[key] = panel.build()
        body['slots2'].append([key,[key],[],key,panel.data['information']['name']])
        pc['parts'][key] = key
    info = read('info_interior_preview.json')
    info.update(Configuration='Prerunner | Deformable body',
                Description='Rear-mid supercharged V8, selectable 4WD, twin vertical spares, removable panels and laminated safety glazing.')
    mat = read('interior.materials.json')['stratos_int_clear_glass']
    mat.update(name='stratos_bp_fracture',mapTo='stratos_bp_fracture')
    mat['Stages'][0].update(baseColorMap='/vehicles/stratos/stratos_fracture.png',
                            opacityMap='/vehicles/stratos/stratos_fracture_mask.png',
                            baseColorFactor=[.65,.78,.85,1],opacityFactor=.54,roughnessFactor=.31)
    return {'stratos_body.jbeam':parts,'body_physics.pc':pc,'info_body_physics.json':info,
            'body.materials.json':{mat['name']:mat}}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--deploy',action='store_true')
    args = parser.parse_args()
    outputs = files()
    for name,obj in outputs.items():
        nl = '\r\n' if name.endswith('.json') else '\n'
        (MOD/name).write_text(json.dumps(obj,indent=2)+'\n',encoding='utf-8',newline=nl)
    art = fracture()
    art.getchannel('A').convert('RGB').save(MOD/'stratos_fracture_mask.png')
    art.convert('RGB').save(MOD/'stratos_fracture.png')
    if args.deploy:
        assert DEPLOY.is_dir()
        for name in ['stratos_body.dae','stratos_fracture.png','stratos_fracture_mask.png',*reversed(outputs)]:
            shutil.copyfile(MOD/name, DEPLOY/name)
