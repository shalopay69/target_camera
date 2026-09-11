"""Check a straight seating path of TILT into its adapter, native X direction."""
import json
import cadquery as cq
from base import ROOT,OUT,cyl
from adapter import build_adapter
s=build_adapter();raw=cq.importers.importStep(str(ROOT/'audit_work/servo3d/ST3215.step')).val().Solids();r=[]
for d in (40,30,20,10,5,2,1,.5,.1,0):
 overlaps={}
 for i,b in enumerate(raw[:6]):
  if not b.isValid():continue
  q=b.translate((-.6-d,0,0));v=q.intersect(s).Volume()
  if v>1e-5:overlaps[str(i)]=v
 r.append({'offset_above_seat_mm':d,'overlaps_mm3':overlaps});print(r[-1],flush=True)
(OUT/'tilt_insertion_metrics.json').write_text(json.dumps({'path':'nativeX -40.6 to -0.6; sampled, not swept certification','samples':r},indent=2))
