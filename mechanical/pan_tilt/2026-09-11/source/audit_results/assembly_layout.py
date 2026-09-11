"""Control layout grounded in source mounting holes. No print geometry changes.
Official model is the ST3215 archive labelled SCS215 internally.
World: table Z=0, actual PAN shaft vertical. Holder's round hole is aligned first.
"""
import pathlib,cadquery as cq,numpy as np
ROOT=pathlib.Path(__file__).resolve().parents[1];OUT=ROOT/'audit_results'
def load(p):return cq.importers.importStep(str(p)).val()
def pan_pose(s):return s.rotate((0,0,0),(1,0,0),90).translate((6.85,0,40.8))
def tilt_pose(s):return s.rotate((0,0,0),(0,1,0),90).rotate((0,0,0),(0,0,1),90).translate((-28.35,0,66.65))
def holder_to_native(s):
 # Xn=-Yh-5.65, Yn=-Xh+27.3, Zn=-Zh-5.5. det=+1.
 return s.rotate((0,0,0),(1,-1,0),180).translate((-5.65,27.3,-5.5))
def box(a,b,c,d,e,f):return cq.Solid.makeBox(b-a,d-c,f-e,cq.Vector(a,c,e))
def cyl(r,h,p,d=(0,0,1)):return cq.Solid.makeCylinder(r,h,cq.Vector(*p),cq.Vector(*d))
PAN_AXIS=(-18.65,0,50.4);TILT_AXIS=(-28.35,0,92.15)
def build():
 parts={};groups={};sources={}
 def add(n,s,g,src):parts[n]=s;groups[n]=g;sources[n]=src
 raw_servo=load(ROOT/'audit_work/servo3d/ST3215.step').Solids()
 for i in range(6):
  s=raw_servo[i]
  fixed=OUT/f'servo_part_{i}_control_healed.step'
  if fixed.exists():s=load(fixed)
  add(f'PAN_body_{i}',pan_pose(s),0,'official STEP'+(' healed' if fixed.exists() else ''))
  add(f'TILT_body_{i}',tilt_pose(s),1,'official STEP'+(' healed' if fixed.exists() else ''))
 # official main horn rotated 45 degrees about its own axis to match square PAN pattern.
 add('PAN_horn',pan_pose(raw_servo[6].rotate((-25.5,0,0),(-25.5,1,0),45)),1,'official STEP; 45 deg square alignment')
 add('TILT_horn',tilt_pose(raw_servo[6]),2,'official STEP')
 leg=load(ROOT/'audit_work/PAN_leg_ST3215_v2/PAN_leg_ST3215.step')
 # Mount controls exported in the same actual vertical PAN frame.
 for name,sign in [('Left',-1),('Right',1)]:
  mount=load(OUT/f'{name}_mount_control.step')
  add(name+'_mount',mount,0,'exact source STL')
  add(name+'_leg',leg.translate((0,15.36,0)) if sign==1 else leg.rotate((0,0,0),(0,0,1),180).translate((0,-15.36,0)),0,'exact source STEP')
  for x in [-5,5]:
   for z in [26.1,36.1]:
    p=(x,sign*18.36,z);s=cyl(1.5,6,p,(0,-sign,0)).fuse(cyl(2.75,2.4,p,(0,sign,0)))
    add(f'{name}_leg_screw_{x}_{z}',s,0,'M3x6 envelope, length provisional')
 direct=load(ROOT/'audit_work/Direct_PAN_Back_Mount_ST3215/exports/Direct_PAN_Back_Mount_ST3215.step')
 add('direct_mount',tilt_pose(direct),1,'exact STEP')
 for y in [-14.7,-4.7]:
  for z in [-5,5]:
   # 5 mm screw: 3 mm polymer + 2 mm into 2.4 mm horn rim, conditional.
   s=cyl(1.5,5,(13.25,y,z),(1,0,0)).fuse(cyl(2.75,2.4,(13.25,y,z),(-1,0,0)))
   add(f'PAN_mount_screw_{y}_{z}',tilt_pose(s),1,'M3x5 envelope, thread unconfirmed')
 H=ROOT/'audit_work/esp32_tilt_holder_release/artifacts/esp32_tilt_holder'
 hp={'ESP_frame':load(H/'esp32_tilt_main_frame.step'),'ESP_left_cover':load(H/'esp32_tilt_left_cover.step').translate((-13.3,0,6.5)),'ESP_right_cover':load(H/'esp32_tilt_right_cover.step').translate((13.3,15.24,6.5))}
 for n,s in hp.items():add(n,tilt_pose(holder_to_native(s)),2,'exact STEP')
 # Explicit reference electronics; nominal heights follow previous project dimensions.
 hp={'ESP_PCB_reference':box(-14.5,14.5,0,57,3,4.6),'ESP_left_header_reference':box(-14.57,-12.03,.1,50.9,4.6,6),'ESP_right_header_reference':box(12.03,14.57,.1,50.9,4.6,6),'ESP_processor_reference':box(-8,8,18,33,0,3),'USB_left_reference':box(-10,-1,-1,7,4.6,8),'USB_right_reference':box(1,10,-1,7,4.6,8),'OV3660_reference':box(-4.5,4.5,30,39,4.6,8).fuse(cyl(4,5,(0,34.5,8)))}
 for n,s in hp.items():add(n,tilt_pose(holder_to_native(s)),2,'REFERENCE envelope; electronics unmeasured geometry, not certified')
 for label,x,y in [('left13',-17.8,6.35),('left4',-17.8,44.45),('right45',17.8,16.51),('right38',17.8,29.21)]:
  s=cyl(1.5,8,(x,y,1)).fuse(cyl(2.75,2.4,(x,y,9)));add('ESP_cover_screw_'+label,tilt_pose(holder_to_native(s)),2,'M3x8 envelope')
 for y in [12.85,26.85]:
  # Head inside (x=14.7), horn outside x=17.7. Slot screw shifted 0.3 mm to official 14 mm pattern.
  s=cyl(1.5,5,(14.7,y,-5.5),(1,0,0)).fuse(cyl(2.75,2.4,(14.7,y,-5.5),(-1,0,0)))
  add('ESP_horn_screw_'+str(y),tilt_pose(holder_to_native(s)),2,'M3x5 envelope; real thread unconfirmed')
 # Provisional stock screw envelopes. Manufacturer STEP pilot bores are 1.6 mm;
 # real screw diameter/head/length must still be checked against the user's hardware.
 for servo,transform,group in [('PAN',pan_pose,0),('TILT',tilt_pose,1)]:
  for face,xs,y,sgn,length in [('front',([-17.2,3.5] if servo=='PAN' else [3.5]),7.9,-1,3.0),('rear',([-17.2,7.25] if servo=='PAN' else [7.25]),-27.3,1,4.0)]:
   for x in xs:
    for z in [-10.25,10.25]:
     s=cyl(1.0,length,(x,y,z),(0,sgn,0)).fuse(cyl(1.75,1.3,(x,y,z),(0,-sgn,0)))
     add(f'{servo}_stock_{face}_{x}_{z}',transform(s),group,'PROVISIONAL M2x3 front / M2x4 rear, head 3.5x1.3; verify real hardware')
 return parts,groups,sources

def pose(parts,groups,pan=0,tilt=0):
 ans={}
 for n,s in parts.items():
  q=s
  if groups[n]==2:q=q.rotate(TILT_AXIS,tuple(np.array(TILT_AXIS)+[1,0,0]),tilt)
  if groups[n]>0:q=q.rotate(PAN_AXIS,tuple(np.array(PAN_AXIS)+[0,0,1]),pan)
  ans[n]=q
 return ans
if __name__=='__main__':
 import json
 p,g,src=build();a=cq.Assembly(name='CONTROL_NOT_APPROVED')
 for n,s in p.items():a.add(s,name=n.replace('.','_'),color=cq.Color('#e0b955' if 'screw' in n else '#4d7a9b' if 'body' in n else '#ea9448' if 'mount' in n or 'leg' in n else '#55a686'))
 a.save(str(OUT/'full_control_nominal.step'))
 (OUT/'assembly_manifest.json').write_text(json.dumps({'pan_axis':PAN_AXIS,'tilt_axis':TILT_AXIS,'parts':{n:{'group':g[n],'source':src[n],'valid':s.isValid(),'volume':s.Volume()} for n,s in p.items()},'limitations':['Stock servo mount screws represented by unconfirmed M2 envelopes','Electronics reference envelopes are not measured CAD','Official rear housing invalid if healing unsuccessful','PAN floor clearance differs from 15mm requirement']},indent=2));print('Exported',len(p),'control bodies',flush=True)
