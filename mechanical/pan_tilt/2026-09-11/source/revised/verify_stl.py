from pathlib import Path
import numpy as np,json,struct
out=Path(__file__).resolve().parents[2]/'PAN_TILT_measured_2026-09-09';report={}
for p in sorted(out.glob('*.stl')):
 data=p.read_bytes();n=struct.unpack_from('<I',data,80)[0];assert len(data)==84+50*n
 dt=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')]);t=np.frombuffer(data,dt,count=n,offset=84)['vertices'].astype(float)
 verts,inv=np.unique(t.reshape(-1,3),axis=0,return_inverse=True);faces=inv.reshape(-1,3)
 edges=np.concatenate([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]]);canonical=np.sort(edges,axis=1);uniq,edgeinv,counts=np.unique(canonical,axis=0,return_inverse=True,return_counts=True)
 orientation=np.bincount(edgeinv,weights=np.where(edges[:,0]<edges[:,1],1,-1))
 parent=list(range(len(verts)))
 def root(x):
  while parent[x]!=x:parent[x]=parent[parent[x]];x=parent[x]
  return x
 for a,b in uniq:
  ra,rb=root(a),root(b)
  if ra!=rb:parent[rb]=ra
 comps=len({root(i) for i in range(len(verts))})
 volume=float(np.einsum('ij,ij->i',t[:,0],np.cross(t[:,1],t[:,2])).sum()/6)
 r={'triangles':n,'watertight':bool(np.all(counts==2)),'consistent_winding':bool(np.all(orientation==0)),'components':comps,'volume_mm3':volume}
 report[p.name]=r;print(p.name,r)
 assert r['watertight'] and r['consistent_winding'] and comps==1 and volume>0,p
(out/'stl_validation.json').write_text(json.dumps(report,indent=2))
