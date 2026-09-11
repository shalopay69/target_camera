"""Revised base, world coordinates. Pilots require M3x0.5 cutting taps.

Original audit and released geometry are read-only inputs.
"""
from pathlib import Path
import importlib.util
import cadquery as cq

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent / 'exports'
RISE = 2.4
PAD_EXTENSION = 2.0
CONTACT_Y = 15.36 + PAD_EXTENSION
HOLE_Z = (28.5, 38.5)

def cyl(r, h, p, d=(0,0,1)):
    return cq.Solid.makeCylinder(r,h,cq.Vector(*p),cq.Vector(*d))

def box(x0,x1,y0,y1,z0,z1):
    return cq.Solid.makeBox(x1-x0,y1-y0,z1-z0,cq.Vector(x0,y0,z0))

def build_mount(name):
    sign = 1 if name == 'Right' else -1
    # Re-import the validated v2 B-Rep to avoid accumulating tolerances on
    # source STL-derived faces during a second sequence of booleans.
    s=cq.importers.importStep(str(ROOT/'revised/exports'/f'PAN_{name}_mount_M3x6_v2.step')).val()
    # Match the 6 mm stock screw while preserving prior tip positions in
    # the short blind holes: +3 mm front bearing, +2 mm rear bearing.
    def native(q):return q.rotate((0,0,0),(1,0,0),90).translate((6.85,0,40.8+RISE))
    z=10.25 if sign==-1 else -10.25
    for face,xs,y,sgn,extra in [('front',(-17.2,3.5),7.9,1,3.0),('rear',(-17.2,7.25),-27.3,-1,2.0)]:
        for x in xs:
            s=s.fuse(native(cyl(2.7,extra+.05,(x,y-sgn*.05,z),(0,sgn,0))),tol=.001)
            s=s.cut(native(cyl(1.2,extra+2.0,(x,y-sgn*1.7,z),(0,sgn,0))),tol=.001)
    # Rear case corner: remove the entire diagnosed overlap envelope plus
    # 0.3 mm, rather than depend on booleans against the invalid reference shell.
    ya,yb=sorted((sign*8.7,sign*9.51))
    s=s.cut(box(-1.4,11.4,ya,yb,16.2,17.71),tol=.001)
    return s.clean()

def build_leg():
    spec=importlib.util.spec_from_file_location('original_leg',ROOT/'audit_work/PAN_leg_ST3215_v2/pan_leg_cad.py')
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    # Correct native-axis confusion in old height formula, without altering old file.
    mod.mounting_group_height=lambda:15.0+18.5
    return mod.build_pan_leg().val()

def build_base():
    leg=build_leg();parts={}
    for name,sign in [('Left',-1),('Right',1)]:
        parts[name+'_mount']=build_mount(name)
        parts[name+'_leg']=(leg if sign==1 else leg.rotate((0,0,0),(0,0,1),180)).translate((0,sign*CONTACT_Y,0))
        for x in (-5,5):
            for z in HOLE_Z:
                p=(x,sign*(CONTACT_Y+3),z)
                parts[f'{name}_leg_screw_{x}_{z}']=cyl(1.5,6,p,(0,-sign,0)).fuse(cyl(2.75,2.4,p,(0,sign,0)))
    return parts

def export():
    OUT.mkdir(exist_ok=True,parents=True)
    p=build_base()
    unique={'PAN_leg_M3x6_v3':build_leg(),'PAN_Left_mount_M3x6_v2':p['Left_mount'],'PAN_Right_mount_M3x6_v2':p['Right_mount']}
    for name,s in unique.items():
        cq.exporters.export(s,str(OUT/(name+'.step')))
        cq.exporters.export(s,str(OUT/(name+'.stl')),tolerance=.02,angularTolerance=.1)
    a=cq.Assembly(name='BASE_M3x6_REVIEW')
    for name,s in p.items():a.add(s,name=name.replace('.','_'),color=cq.Color('#47899f' if 'mount' in name else '#e9b365' if 'leg_screw' not in name else '#a0a0a0'))
    a.save(str(OUT/'base_M3x6_review.step'))
    return p

if __name__=='__main__':export()
