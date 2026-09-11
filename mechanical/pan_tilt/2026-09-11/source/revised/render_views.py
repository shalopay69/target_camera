"""Orthographic previews from the exact revised B-Rep tessellation (no AI imagery)."""
import math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from PIL import Image,ImageDraw,ImageFont
from pathlib import Path
import cadquery as cq
from assembly import build,pose
from base import build_base,OUT,build_leg
from holder import build_holder
from adapter import build_adapter
OUT.mkdir(exist_ok=True,parents=True)
font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',24)
small=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',18)
def render(parts,path,direction=(1,-1,.8),size=(1000,850)):
 triangles=[];colors=[]
 for name,s in parts.items():
  vs,fs=s.tessellate(.05,.18);vs=np.array([v.toTuple() for v in vs]);t=vs[np.array(fs)]
  color=(.62,.65,.67) if ('screw' in name or 'stock' in name or 'horn' in name) else (.20,.27,.34) if 'body' in name else (.21,.60,.42) if '_reference' in name else (.22,.66,.74) if 'ESP' in name else (.9,.60,.25)
  n=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]);n/=np.maximum(np.linalg.norm(n,axis=1)[:,None],1e-12)
  light=np.array([.35,-.4,.85]);light/=np.linalg.norm(light)
  shade=.55+.45*np.abs(n@light)
  triangles.extend(t);colors.extend(np.array(color)[None,:]*shade[:,None])
 t=np.array(triangles);lo=t.min(axis=(0,1));hi=t.max(axis=(0,1));center=(lo+hi)/2;span=max(hi-lo)*.56
 fig=plt.figure(figsize=(size[0]/120,size[1]/120),dpi=120);ax=fig.add_axes([0,0,1,1],projection='3d',proj_type='ortho')
 ax.add_collection3d(Poly3DCollection(t,facecolors=colors,edgecolors='none',linewidths=0,zsort='average'))
 ax.set(xlim=(center[0]-span,center[0]+span),ylim=(center[1]-span,center[1]+span),zlim=(center[2]-span,center[2]+span));ax.set_box_aspect((1,1,1));ax.set_axis_off()
 ax.view_init(elev=math.degrees(math.atan2(direction[2],math.hypot(*direction[:2]))),azim=math.degrees(math.atan2(direction[1],direction[0])))
 fig.savefig(path,dpi=120,facecolor='white');plt.close(fig)

def panel(name,title,sub,parts,dirs):
 images=[]
 for i,d in enumerate(dirs):
  path=OUT/(name+f'_view{i}.png');render(parts,path,d,(800,750));images.append(Image.open(path).convert('RGB'))
 canvas=Image.new('RGB',(1600,850),'white');draw=ImageDraw.Draw(canvas);draw.text((32,18),title,font=font,fill='#20394a');draw.text((32,53),sub,font=small,fill='#526674')
 for i,im in enumerate(images):canvas.paste(im,(800*i,90))
 canvas.save(OUT/(name+'.png'))
p,g,src=build()
render(p,OUT/'assembly_preview.png',(-1,-1,.6),(1300,1200))
base={n:s for n,s in p.items() if g[n]==0}
panel('base_views','Основание PAN: исправленная геометрия','15 мм под корпусом • резьбовые площадки 3,5 мм • две одинаковые ножки',base,[(1,-1,.7),(1,0,.15)])
panel('adapter_views','Переходник PAN–TILT','Центральная площадка 4 мм • освобождение над головками • корпусные винты 6 мм',{'adapter':build_adapter()},[(-1,1,.7),(1,-1,.7)])
panel('holder_views','Держатель ESP: рама и две накладки','Плата 1,5 мм • колодки 3 мм • пайка 3 мм • 20 + 6 каналов',build_holder(),[(-1,-1,1),(1,1,-.7)])
print('Rendered four preview artifacts')
