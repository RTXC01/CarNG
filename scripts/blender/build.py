"""Build in a factory-startup background process only. See README."""
import bpy, bmesh, json, os, sys, traceback
from math import *
from mathutils import Vector, Matrix
from pathlib import Path
src=Path(__file__).resolve().parent
root=src.parents[1]
def read(n): return json.loads((root/'engineering'/n).read_text())
V=read('vehicle_spec.json')
H=read(V['layout'])
R=V['wheel']['diameter']/2
B=V['wheel']['section']/2
W=V['width']/2-B
L=V['wheelbase']
mid=V['length']/2-V['front_overhang']
nose=-V['front_overhang']
tail=nose+V['length']
sides=(-1,1)
def build():
    global sc
    assert bpy.app.background, 'Use factory-startup in background'
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc=bpy.context.scene
    sc.name='STRATOS  •  Packaging'
    sc.unit_settings.system='METRIC'
    sc.unit_settings.length_unit='METERS'
    for name in ['library','wheels','structure','body','cab','trim','package','rig','studio']:
        path=src/(name+'.py')
        exec(compile(path.read_text(encoding="utf-8"),str(path),'exec'),globals())
if __name__=='__main__':
    with (root/'builds/build.log').open('w') as log:
        try:
            build()
            print('OK',len(sc.objects),file=log)
        except Exception:
            traceback.print_exc(file=log)
            raise
