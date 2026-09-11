"""P04 direct adapter; native TILT coordinates, original sources read-only."""
from pathlib import Path
import cadquery as cq
TILT_NATIVE_SHIFT_X=-0.6
ROOT=Path(__file__).resolve().parents[1]
OUT=Path(__file__).parent/'exports'
PARAMS=dict(plate_inner_x=12.25,plate_outer_x=16.25,plate_thickness=4.0,front_inner_y=6.4,front_outer_y=7.9,rear_inner_y=-25.6,rear_outer_y=-27.3,tab_width=6.0,front_tab_x_min=-.1,pan_relief_depth=.6,pan_land_radius=10.0,tilt_native_shift_x=-.6,rear_tab_x_min=4.2,pan_hole_diameter=3.4,stock_hole_diameter=2.4)
def box(a,b,c,d,e,f):return cq.Solid.makeBox(b-a,d-c,f-e,cq.Vector(a,c,e))
def cyl(r,h,p,d):return cq.Solid.makeCylinder(r,h,cq.Vector(*p),cq.Vector(*d))
def build_adapter():
 s=box(12.25,16.25,-25.8,6.4,-12.25,12.25)
 for z0,z1 in [(-13.25,-7.25),(7.25,13.25)]:
  for ya,yb in [(6.4,10.9),(-29.3,-25.6)]:
   tab=cq.Workplane(obj=box(-.1 if ya>0 else 4.2,13.25,ya,yb,z0,z1)).edges('|Y').fillet(1).val()
   s=s.fuse(tab)
  for pts in [[(9.15,6.4),(13.25,6.4),(13.25,2.9)],[(9.15,-25.6),(13.25,-25.6),(13.25,-22.1)]]:
   rib=cq.Workplane('XY',origin=(0,0,z0)).polyline(pts).close().extrude(z1-z0).val()
   s=s.fuse(rib)
 s=s.clean()
 # Round concave gusset/plate roots without reducing mounting-hole ligaments.
 edges=[e for e in s.Edges() if e.geomType()=='LINE' and abs(e.tangentAt().z)>.99 and abs(e.Center().x-12.25)<.001 and (-24<e.Center().y<5)]
 if edges:s=s.fillet(.8,edges).clean()
 for y in [-14.7,-4.7]:
  for z in [-5,5]:s=s.cut(cyl(1.7,4.6,(11.95,y,z),(1,0,0)))
 for x,y0,h in [(2.9,6.1,5.1),(6.65,-29.6,4.3)]:
  for z in [-10.25,10.25]:s=s.cut(cyl(1.2,h,(x,y0,z),(0,1,0)))
 # Circular land retains the official horn bearing footprint and full screw grip.
 # Raised outer deck clears the taller PAN stock-screw heads through yaw.
 # Central 10 mm radius land keeps the 4 mm M3 grip on the factory horn.
 ring=box(10.75,12.25001,-25.8,6.4,-12.25,12.25).cut(cyl(10,2,(10.5,-9.7,0),(1,0,0)))
 s=s.fuse(ring)
 relief=box(12.75,16.55,-40,20,-25,25).cut(cyl(10,4.2,(12.5,-9.7,0),(1,0,0)))
 return s.cut(relief).clean()
def export_model():
 OUT.mkdir(exist_ok=True)
 s=build_adapter()
 assert s.isValid() and len(s.Solids())==1
 cq.exporters.export(s,str(OUT/'adapter.step'))
 cq.exporters.export(s,str(OUT/'adapter.stl'),tolerance=.03,angularTolerance=.08)
 return s
if __name__=='__main__':export_model()
