import json,math,numpy as np,cadquery as cq
from assembly import build,pose,PAN_AXIS,TILT_AXIS,OUT
from pathlib import Path
p,g,src=build();dest=Path(__file__).resolve().parents[2]/'PAN_TILT_measured_2026-09-09'
r={'sweeps':{},'limits':['Motion sampled on larger side-mount geometry before final rear relief; final material removal cannot introduce collisions','Mesh bound uses 0.05 mm allowance; source servo rear B-Rep invalid; no physical certification','Factory horn/body pairs excluded; shaft/horn excluded by original motion script']}
for kind,axis in [('pan',PAN_AXIS),('tilt',TILT_AXIS)]:
 d=np.load(OUT/(kind+'_sweep.npz'));records=[]
 for j,(a,b) in enumerate(d['pairs']):
  if set((a,b))==set((kind.upper()+'_body_1',kind.upper()+'_horn')):continue
  moving=a if (g[a]>0 if kind=='pan' else g[a]==2) else b
  bb=p[moving].BoundingBox()
  coords=[(x,y) for x in (bb.xmin,bb.xmax) for y in (bb.ymin,bb.ymax)] if kind=='pan' else [(y,z) for y in (bb.ymin,bb.ymax) for z in (bb.zmin,bb.zmax)]
  c=axis[:2] if kind=='pan' else axis[1:];rad=max(math.hypot(x-c[0],y-c[1]) for x,y in coords)
  idx=int(d['distances'][:,j].argmin());dist=float(d['distances'][idx,j]);allow=2*rad*math.sin(math.radians(.25)/2);bound=dist-allow-.05
  records.append({'a':str(a),'b':str(b),'sample_min':dist,'sample_angle':float(d['angles'][idx]),'between_samples_allowance':allow,'estimated_lower_bound':bound})
 records.sort(key=lambda v:v['estimated_lower_bound']);r['sweeps'][kind]={'minimum_bound':records[0]['estimated_lower_bound'],'worst_pairs':records[:10]}
 for item in records[:2]:
  q=pose(p,g,pan=item['sample_angle'] if kind=='pan' else 0,tilt=item['sample_angle'] if kind=='tilt' else 0)
  item['exact_gap_at_sample']=q[item['a']].distance(q[item['b']])
 print(kind,r['sweeps'][kind],flush=True)
(dest/'motion_bounds.json').write_text(json.dumps(r,indent=2))
a=cq.Assembly(name='MEASURED_DIMENSIONS_TRIAL_ASSEMBLY')
for n,s in p.items():
 color='#aaaaaa' if ('screw' in n or 'stock' in n or 'horn' in n) else '#354c61' if 'body' in n else '#49a584' if '_reference' in n else '#4eabc0' if 'ESP_' in n else '#e5a553'
 a.add(s,name=n.replace('.','_'),color=cq.Color(color))
a.save(str(dest/'PAN_TILT_assembly.step'))
print('SAVED ASSEMBLY',len(p),flush=True)
