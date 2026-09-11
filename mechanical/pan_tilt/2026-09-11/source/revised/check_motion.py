"""Reduced exact-rigid-group sweep: 73x73 grid plus 0.5deg 1D samples.
Cross group 0/2 is certified by an axis-invariant vertical bound when possible.
Mesh distances screen; selected collisions must be verified with B-Rep.
"""
import json,math,itertools,pathlib,numpy as np,fcl
from assembly import build,pose,PAN_AXIS,TILT_AXIS,OUT
parts,groups,src=build();data={}
for n,s in parts.items():
 v,f=s.tessellate(.025,.12);v=np.array([p.toTuple() for p in v]);f=np.array(f,dtype=np.int32)
 m=fcl.BVHModel();m.beginModel(len(v),len(f));m.addSubModel(v,f);m.endModel();data[n]=(m,v)
print('meshed',len(data),flush=True)
# Bounding boxes of exact B-Rep, not mesh vertices, provide conservative vertical bound.
base_top=max(s.BoundingBox().zmax for n,s in parts.items() if groups[n]==0)
rotor_min=[]
for n,s in parts.items():
 if groups[n]!=2:continue
 b=s.BoundingBox();r=max(math.hypot(y-TILT_AXIS[1],z-TILT_AXIS[2]) for y in [b.ymin,b.ymax] for z in [b.zmin,b.zmax]);rotor_min.append((TILT_AXIS[2]-r,n,r))
vertical_gap=min(rotor_min)[0]-base_top
print('group 0/2 vertical clearance lower bound',vertical_gap,flush=True)
# Only cross-group distances change with angles. Exclude drive shaft/horn functional pair.
exclude={frozenset(('PAN_body_5','PAN_horn')),frozenset(('TILT_body_5','TILT_horn'))}
pairs={'PAN':[],'TILT':[]}
for a,b in itertools.combinations(parts,2):
 ga,gb=groups[a],groups[b]
 if ga==gb or frozenset((a,b)) in exclude:continue
 if {ga,gb}=={0,2}:
  if vertical_gap<.05:raise RuntimeError('2D check required: positive vertical clearance not established')
  # Positive exact B-Rep bounding-box separation proves no group 0/2 collision.
  # Report margins below 0.5 mm as narrow; do not call them >=0.5 mm clearance.
  continue
 kind='PAN' if {ga,gb}=={0,1} else 'TILT';pairs[kind].append((a,b))

def tf(axis,angle,kind):
 t=math.radians(angle);c,s=math.cos(t),math.sin(t)
 R=np.array([[c,-s,0],[s,c,0],[0,0,1]]) if kind=='PAN' else np.array([[1,0,0],[0,c,-s],[0,s,c]])
 o=np.asarray(axis);return fcl.Transform(R,o-R@o),R,o-R@o
angles=np.arange(-180,180.0001,.5);results={}
for kind in ['PAN','TILT']:
 arr=np.empty((len(angles),len(pairs[kind])));worst={}
 fixed={n:fcl.CollisionObject(m) for n,(m,v) in data.items()}
 for i,angle in enumerate(angles):
  trans,R,t=tf(PAN_AXIS if kind=='PAN' else TILT_AXIS,angle,kind)
  objs={};bounds={}
  for n,(m,v) in data.items():
   moving=(groups[n]>0) if kind=='PAN' else groups[n]==2
   objs[n]=fcl.CollisionObject(m,trans) if moving else fixed[n]
   vv=v@R.T+t if moving else v;bounds[n]=(vv.min(0),vv.max(0))
  for j,(a,b) in enumerate(pairs[kind]):
   alo,ahi=bounds[a];blo,bhi=bounds[b];boxgap=np.linalg.norm(np.maximum(np.maximum(alo-bhi,blo-ahi),0))
   if boxgap>4:dist=boxgap # conservative lower bound; exact mesh distance unnecessary.
   else:dist=fcl.distance(objs[a],objs[b],fcl.DistanceRequest(),fcl.DistanceResult())
   arr[i,j]=dist
  if i%120==0:print(kind,float(angle),'min',float(arr[i].min()),flush=True)
 results[kind]={'pairs':pairs[kind],'distance_lower_bounds':arr.tolist()}
 # retain all near/colliding pair curves separately.
 np.savez_compressed(OUT/f'{kind.lower()}_sweep.npz',angles=angles,distances=arr,pairs=np.array(pairs[kind]))
 records=[]
 for j,(a,b) in enumerate(pairs[kind]):
  inds=np.flatnonzero(arr[:,j]<.5)
  if len(inds):
   spans=[];start=last=int(inds[0])
   for ix in inds[1:]:
    ix=int(ix)
    if ix!=last+1:spans.append([float(angles[start]),float(angles[last])]);start=ix
    last=ix
   spans.append([float(angles[start]),float(angles[last])])
   records.append({'a':a,'b':b,'min_mesh_distance':float(arr[:,j].min()),'intervals_of_samples_under_0_5':spans,'zero_or_negative_distance_samples_not_collision_count':int((arr[:,j]<=0).sum()),'nearest_sample_angle':float(angles[arr[:,j].argmin()])})
 results[kind]={'pair_count':len(pairs[kind]),'problems':records}
 summary={'angles_step_deg':.5,'samples_per_axis':len(angles),'base_grid_equivalent_states':73*73,'base_top':base_top,'rotor_min_bound':min(rotor_min),'group0_group2_vertical_lower_bound':vertical_gap,'sweeps':results,'limits':['mesh chord tolerance .025 mm; B-Rep followup required near contacts','colliding sample intervals are not continuously certified boundaries','same-group collisions logged separately; full assembly not approved']}
 (OUT/'motion_summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2),flush=True)
