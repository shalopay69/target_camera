import json,itertools,math
from assembly import build,OUT
p,g,src=build()
printed=['Left_mount','Right_mount','Left_leg','Right_leg','direct_mount','ESP_frame','ESP_left_cover','ESP_right_cover']
def gap(a,b):
 a=a.BoundingBox();b=b.BoundingBox()
 return math.sqrt(sum(max(x-y,u-v,0)**2 for x,y,u,v in [(a.xmin,b.xmax,b.xmin,a.xmax),(a.ymin,b.ymax,b.ymin,a.ymax),(a.zmin,b.zmax,b.zmin,a.zmax)]))
def overlap(a,b):return 0 if gap(a,b)>1e-5 else max(0,a.intersect(b).Volume())
r={'parts':{},'collisions':[],'invalid_reference_contacts':[],'thread_contacts':[]}
for n in printed:
 s=p[n];r['parts'][n]={'valid':s.isValid(),'solids':len(s.Solids()),'volume':s.Volume()}
 print(n,r['parts'][n],flush=True)
for a,b in itertools.combinations(p,2):
 if a not in printed and b not in printed:continue
 v=overlap(p[a],p[b])
 if v<1e-5:continue
 item={'a':a,'b':b,'volume':v}
 if not(p[a].isValid() and p[b].isValid()):r['invalid_reference_contacts'].append(item);continue
 intentional=any((x.endswith('_mount') and '_leg_screw_' in y and y.startswith(x.split('_')[0])) or (x=='ESP_frame' and y.startswith('ESP_cover_screw_')) for x,y in ((a,b),(b,a)))
 r['thread_contacts' if intentional else 'collisions'].append(item)
 print(item,flush=True)
OUT.mkdir(exist_ok=True);(OUT/'measured_static.json').write_text(json.dumps(r,indent=2))
print('DONE',json.dumps(r),flush=True)
