"""PCB measured heights, inherited reference XY. Not manufacturer-accurate CAD."""
from base import box,cyl
from holder import SHIFT_X
PCB_BOTTOM=5.5
PCB_TOP=7.0
HEADER_TOP=10.0
PIN_TOP=16.5 # selected envelope for user's 'slightly more than 6 mm'
def build_electronics():
 p={'ESP_PCB_reference':box(-14.5,14.5,0,57,PCB_BOTTOM,PCB_TOP),
    'ESP_left_header_reference':box(-14.57,-12.03,.1,50.9,PCB_TOP,HEADER_TOP),
    'ESP_right_header_reference':box(12.03,14.57,.1,50.9,PCB_TOP,HEADER_TOP),
    'ESP_processor_reference':box(-8,8,18,33,2.5,PCB_BOTTOM),
    'USB_left_reference':box(-10,-1,-1,7,PCB_TOP,10.4),
    'USB_right_reference':box(1,10,-1,7,PCB_TOP,10.4),
    'OV3660_reference':box(-4.5,4.5,30,39,PCB_TOP,10.4).fuse(cyl(4,5,(0,34.5,10.4)))}
 for side,x in [('left',-13.3),('right',13.3)]:
  p[f'ESP_{side}_solder_reference']=box(x-1.3,x+1.3,.1,50.9,2.5,5.49)
  for i in range(20):
   y=1.27+2.54*i
   p[f'ESP_{side}_pin_{i}_reference']=box(x-.32,x+.32,y-.32,y+.32,HEADER_TOP,PIN_TOP)
 return {n:s.translate((SHIFT_X,0,0)) for n,s in p.items()}
