"""Revised ESP holder in original holder coordinates, mm.
Nominal PCB/header envelopes only: clamp preload and underside clearance require
actual PCB measurements. M3 pilot bores are not modelled finished threads.
"""
from pathlib import Path
import cadquery as cq
from base import box,cyl,OUT
SHIFT_X=-7.0
SCREW_OFFSET=6.5
BOSS_TOP=10.1
COVER_BOTTOM=10.5
CONTACT_Z=10.0
LUG_HEIGHT=2.5
HOLE_POINTS={'left13':(-19.8+SHIFT_X,6.35),'left4':(-19.8+SHIFT_X,44.45),'right45':(19.8+SHIFT_X,16.51),'right38':(19.8+SHIFT_X,29.21)}

def zslot(x,y,z0,h):
    return cyl(1.6,h,(x,y-.3,z0)).fuse(cyl(1.6,h,(x,y+.3,z0))).fuse(box(x-1.6,x+1.6,y-.3,y+.3,z0,z0+h))

def build_frame():
    s=box(-16.7,16.7,0,51,0,3).cut(box(-12.7,12.7,2,49,-.1,3.1))
    for sign in (-1,1):
        a,b=sorted((sign*14.7,sign*16.7))
        s=s.fuse(box(a,b,0,51,3,8.5))
        a,b=sorted((sign*15.3,sign*23.3))
        ys=(6.35,44.45) if sign<0 else (16.51,29.21)
        for y in ys:s=s.fuse(box(a,b,y-4,y+4,0,BOSS_TOP))
    # PCB underside Z=5.5; solder reaches Z=2.5. Full row corridors
    # avoid assigning inaccurate individual solder-joint coordinates.
    for sign in (-1,1):
        a,b=sorted((sign*12.0,sign*14.6))
        s=s.cut(box(a,b,-.1,51.1,2.0,5.6))
        # Inboard bearing rails, clear of reference processor/USB envelopes.
        a,b=sorted((sign*10.2,sign*11.7))
        s=s.fuse(box(a,b,0,51,0,5.5))
        # End bridges below PCB, clear of solder-row corridors.
        a,b=sorted((sign*10.2,sign*12.0))
        s=s.fuse(box(a,b,0,2,0,3.0)).fuse(box(a,b,49,51,0,3.0))
    s=s.translate((SHIFT_X,0,0))
    # Preserve horn plane and vertical offset; bridge stays outside the PCB seat.
    s=s.fuse(box(9.0,17.7,9,31,0,3)).fuse(box(13.7,17.7,9,31,-9.5,3)).clean()
    edges=[e for e in s.Edges() if e.geomType()=='LINE' and abs(e.Center().x-13.7)<1e-5 and abs(e.Center().z)<1e-5 and e.BoundingBox().ylen>21.99]
    if len(edges)!=1:raise RuntimeError('Expected one lower flange root edge')
    s=s.fillet(1.5,edges)
    for x,y in HOLE_POINTS.values():s=s.cut(cyl(1.25,9.2,(x,y,1.0)))
    s=s.cut(cyl(1.6,4.2,(13.6,12.85,-5.5),(1,0,0)))
    # Original 14.3 mm design pattern; slot accepts actual 14.0 mm horn spacing.
    cut=cyl(1.6,4.2,(13.6,26.85,-5.5),(1,0,0)).fuse(cyl(1.6,4.2,(13.6,27.45,-5.5),(1,0,0))).fuse(box(13.6,17.8,26.85,27.45,-7.1,-3.9))
    return s.cut(cut).clean()

def build_cover(side):
    sign=-1 if side=='left' else 1
    count=20 if sign<0 else 6
    length=count*2.54
    ys=(6.35,44.45) if sign<0 else (1.27,13.97)
    s=box(-2,2,0,length,0,6.5)
    # Nominal header contact extends 0.5 below the old cover, inside seat walls.
    s=s.fuse(box(-1.2,1.2,0,length,-.5,0))
    a,b=sorted((sign*2,sign*10))
    for y in ys:s=s.fuse(box(a,b,y-4,y+4,0,LUG_HEIGHT))
    # Relieve underside above frame wall so header contact occurs before stops.
    a,b=sorted((sign*1.35,sign*3.5))
    s=s.cut(box(a,b,-4,length+4,-.01,.2))
    for i in range(count):
        y=1.27+i*2.54
        straight=box(-.65,.65,y-.65,y+.65,-.6,6.6)
        # Reduced entry chamfer: inter-channel entry web = 0.94 mm.
        entry=(cq.Workplane('XY',origin=(0,y,-.5)).rect(1.6,1.6).workplane(offset=.15).rect(1.3,1.3).loft().val())
        s=s.cut(straight.fuse(entry))
    for i,y in enumerate(ys):
        cutter=cyl(1.6,2.7,(sign*SCREW_OFFSET,y,-.1)) if i==0 else zslot(sign*SCREW_OFFSET,y,-.1,2.7)
        s=s.cut(cutter)
    return s.clean()

def build_holder():
    p={'ESP_frame':build_frame(),'ESP_left_cover':build_cover('left').translate((-13.3+SHIFT_X,0,COVER_BOTTOM)),'ESP_right_cover':build_cover('right').translate((13.3+SHIFT_X,15.24,COVER_BOTTOM))}
    for name,(x,y) in HOLE_POINTS.items():
        p['ESP_cover_screw_'+name]=cyl(1.5,6,(x,y,7)).fuse(cyl(2.75,2.4,(x,y,13)))
    for y in (12.85,26.85):
        p['ESP_horn_screw_'+str(y)]=cyl(1.5,6,(13.7,y,-5.5),(1,0,0)).fuse(cyl(2.75,2.4,(13.7,y,-5.5),(-1,0,0)))
    return p

def export():
    OUT.mkdir(parents=True,exist_ok=True)
    shapes={'ESP_frame_measured_v3':build_frame(),'ESP_left_cover_measured_v3':build_cover('left'),'ESP_right_cover_measured_v3':build_cover('right')}
    for name,s in shapes.items():
        if not s.isValid() or len(s.Solids())!=1:raise RuntimeError('Invalid printed part '+name)
        cq.exporters.export(s,str(OUT/(name+'.step')))
        cq.exporters.export(s,str(OUT/(name+'.stl')),tolerance=.02,angularTolerance=.1)
    return build_holder()
if __name__=='__main__':export()
