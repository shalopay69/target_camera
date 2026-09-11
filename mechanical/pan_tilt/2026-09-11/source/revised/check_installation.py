"""Installation head and driver sweeps at the specified assembly stages."""
import sys,json,math
from assembly import *
from base import cyl
from holder import HOLE_POINTS
p,g,src=build()
def gap(a,b):
 a=a.BoundingBox();b=b.BoundingBox()
 return math.sqrt(sum(max(x-y,u-v,0)**2 for x,y,u,v in [(a.xmin,b.xmax,b.xmin,a.xmax),(a.ymin,b.ymax,b.ymin,a.ymax),(a.zmin,b.zmax,b.zmin,a.zmax)]))
def hits(s,obs):
 return {n:max(0,s.intersect(q).Volume()) for n,q in obs.items() if gap(s,q)<1e-6 and s.intersect(q).Volume()>1e-5}
def stages(maxgroup,omit=()):return {n:s for n,s in p.items() if g[n]<=maxgroup and n not in omit}
r={'fasteners':{},'limits':['Head/driver sweeps include only a 25mm straight tool segment, not handle/hand geometry','Stock screws use user approximate 2x6 / head 3.5x1.5 envelope','TILT body insertion tested separately; cable routing not modeled']}
def record(name,pos,d,headr,headh,transform,obs):
 route=transform(cyl(headr,30,pos,d));tip=tuple(pos[i]+d[i]*headh for i in range(3));tool=transform(cyl(3.67 if headr>2 else 1.5,25,tip,d))
 r['fasteners'][name]={'head_route_hits':hits(route,obs),'driver_hits':hits(tool,obs)}
for side,sign in [('Left',-1),('Right',1)]:
 for x in (-5,5):
  for z in (28.5,38.5):
   n=f'{side}_leg_screw_{x}_{z}';record(n,(x,sign*20.36,z),(0,sign,0),2.75,2.4,lambda s:s,stages(0,(n,)))
for servo,trans,gr in [('PAN',pan_pose,0),('TILT',tilt_pose,1)]:
 for face,xs,y,sign in [('front',[-17.2,3.5] if servo=='PAN' else [3.5],10.9,1),('rear',[-17.2,7.25] if servo=='PAN' else [7.25],-29.3,-1)]:
  for x in xs:
   for z in (-10.25,10.25):
    n=f'{servo}_stock_{face}_{x}_{z}';obs=stages(gr,(n,))
    if servo=='PAN':obs={k:s for k,s in obs.items() if '_leg' not in k}
    record(n,(x,y,z),(0,sign,0),1.75,1.5,trans,obs)
for y in (-14.7,-4.7):
 for z in (-5,5):
  n=f'PAN_mount_screw_{y}_{z}';obs={k:s for k,s in stages(1,(n,)).items() if not k.startswith('TILT_')};record(n,(12.25,y,z),(-1,0,0),2.75,2.4,adapter_pose,obs)
for y in (12.85,26.85):
 n='ESP_horn_screw_'+str(y);obs={k:s for k,s in p.items() if k!=n and not(k.endswith('_reference') or 'cover' in k)};record(n,(13.7,y,-5.5),(-1,0,0),2.75,2.4,holder_pose,obs)
for label,(x,y) in HOLE_POINTS.items():
 n='ESP_cover_screw_'+label;record(n,(x,y,13),(0,0,1),2.75,2.4,holder_pose,{k:s for k,s in p.items() if k!=n})
(OUT/'installation_metrics.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2),flush=True)
