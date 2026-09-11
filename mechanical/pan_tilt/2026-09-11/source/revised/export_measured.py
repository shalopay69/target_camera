from pathlib import Path
import cadquery as cq,json,hashlib
from base import build_mount,build_leg
from holder import build_frame,build_cover
from adapter import build_adapter
OUT=Path(__file__).resolve().parents[2]/'PAN_TILT_measured_2026-09-09'
OUT.mkdir(exist_ok=True)
parts={'01_PAN_leg_x2':build_leg(),'02_PAN_left_side':build_mount('Left'),'03_PAN_right_side':build_mount('Right'),'04_PAN_TILT_adapter':build_adapter(),'05_ESP_frame':build_frame(),'06_ESP_left_cover':build_cover('left'),'07_ESP_right_cover':build_cover('right')}
manifest={}
for name,s in parts.items():
 assert s.isValid() and len(s.Solids())==1,name
 # Preserve common authored coordinate system in STEP. Normalize STL placement
 # to zero lower Z, without changing orientation or scale.
 b=s.BoundingBox();stl=s.translate((0,0,-b.zmin))
 cq.exporters.export(s,str(OUT/(name+'.step')))
 cq.exporters.export(stl,str(OUT/(name+'.stl')),tolerance=.02,angularTolerance=.1)
 manifest[name]={'quantity':2 if name.startswith('01') else 1,'valid':True,'solids':1,'volume_mm3':s.Volume(),'bbox_mm':[b.xlen,b.ylen,b.zlen],'stl_translation':[0,0,-b.zmin]}
 print(name,manifest[name],flush=True)
(OUT/'geometry_manifest.json').write_text(json.dumps(manifest,indent=2))
