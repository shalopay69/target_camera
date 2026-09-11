"""Revised assembly; retains original servo/electronics reference geometry."""
import sys
import numpy as np
import cadquery as cq
from base import ROOT,OUT,build_base,RISE
from holder import build_holder,SHIFT_X
sys.path.insert(0,str(ROOT/'audit_results'))
import assembly_layout as old
PAN_AXIS=tuple(np.array(old.PAN_AXIS)+[0,0,RISE])
TILT_RISE=.6
TILT_AXIS=tuple(np.array(old.TILT_AXIS)+[0,0,RISE+TILT_RISE])
def pan_pose(s):return old.pan_pose(s).translate((0,0,RISE))
def adapter_pose(s):return old.tilt_pose(s).translate((0,0,RISE))
def tilt_pose(s):return old.tilt_pose(s).translate((0,0,RISE+TILT_RISE))
def holder_pose(s):return tilt_pose(old.holder_to_native(s))
def build():
    from adapter import build_adapter
    p,g,src=old.build()
    keep={n:s for n,s in p.items() if n.startswith(('PAN_body','TILT_body')) or n in ('PAN_horn','TILT_horn')}
    p={}
    for n,s in keep.items():
        dz=RISE+(TILT_RISE if n.startswith(('TILT_','ESP_','USB_','OV3660_')) else 0)
        # Holder X axis maps to world +X; move references with new board seat.
        p[n]=s.translate((SHIFT_X if n.endswith('_reference') else 0,0,dz))
    # Measured stock hardware: preserve the previous safe nominal tip positions.
    for servo,trans,group in [('PAN',pan_pose,0),('TILT',tilt_pose,1)]:
        for face,xs,y,d in [('front',[-17.2,3.5] if servo=='PAN' else [3.5],10.9,-1),('rear',[-17.2,7.25] if servo=='PAN' else [7.25],-29.3,1)]:
            for x in xs:
                for z in (-10.25,10.25):
                    n=f'{servo}_stock_{face}_{x}_{z}'
                    s=old.cyl(1,6,(x,y,z),(0,d,0)).fuse(old.cyl(1.75,1.5,(x,y,z),(0,-d,0)))
                    p[n]=trans(s);g[n]=group;src[n]='user approximate dimensions 2x6, head 3.5x1.5; thread envelope'
    from electronics import build_electronics
    for n,s in build_electronics().items():
        p[n]=holder_pose(s);g[n]=2;src[n]='measured vertical stack; XY reference assumptions documented'
    for n,s in build_base().items():p[n]=s;g[n]=0;src[n]='revised/base.py'
    p['direct_mount']=adapter_pose(build_adapter());g['direct_mount']=1;src['direct_mount']='revised/adapter.py'
    for y in (-14.7,-4.7):
        for z in (-5,5):
            n=f'PAN_mount_screw_{y}_{z}';s=old.cyl(1.5,6,(12.25,y,z),(1,0,0)).fuse(old.cyl(2.75,2.4,(12.25,y,z),(-1,0,0)))
            p[n]=adapter_pose(s);g[n]=1;src[n]='M3x6 conservative head 5.5x2.4'
    for n,s in build_holder().items():p[n]=holder_pose(s);g[n]=2;src[n]='revised/holder.py; nominal clamping pose'
    return p,{n:g[n] for n in p},{n:src[n] for n in p}
def pose(parts,groups,pan=0,tilt=0):
    q={}
    for n,s in parts.items():
        if groups[n]==2:s=s.rotate(TILT_AXIS,tuple(np.array(TILT_AXIS)+[1,0,0]),tilt)
        if groups[n]>0:s=s.rotate(PAN_AXIS,tuple(np.array(PAN_AXIS)+[0,0,1]),pan)
        q[n]=s
    return q
if __name__=='__main__':
    p,g,src=build();a=cq.Assembly(name='PAN_TILT_M3x6_NOMINAL_REVIEW')
    for n,s in p.items():
        color='#aaaaaa' if ('screw' in n or 'stock' in n or 'horn' in n) else '#354c61' if 'body' in n else '#49a584' if '_reference' in n else '#4eabc0' if 'ESP_' in n else '#e5a553'
        a.add(s,name=n.replace('.','_'),color=cq.Color(color))
    a.save(str(OUT/'PAN_TILT_M3x6_nominal_review.step'))
    print('Exported',len(p),'bodies; M3x6',sum('screw' in n for n in p),'stock',sum('stock' in n for n in p))
