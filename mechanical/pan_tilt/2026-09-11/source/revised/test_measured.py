import unittest
from holder import build_frame,build_cover,build_holder,SHIFT_X
from base import box
class MeasuredFit(unittest.TestCase):
 def test_solder_clearance(self):
  frame=build_frame()
  # Measured 3 mm underside protrusion; revised PCB lower face at 5.5.
  for x in (-13.3,13.3):
   envelope=box(x+SHIFT_X-1.3,x+SHIFT_X+1.3,.1,50.9,2.5,5.49)
   self.assertLess(max(0,frame.intersect(envelope).Volume()),1e-5)
 def test_measured_header_contact(self):
  p=build_holder()
  for side,x,y0,y1 in [('left',-13.3,0,50.8),('right',13.3,15.24,30.48)]:
   header=box(x+SHIFT_X-1.27,x+SHIFT_X+1.27,y0,y1,7,10)
   cover=p['ESP_'+side+'_cover']
   self.assertLess(max(0,cover.intersect(header).Volume()),1e-5)
   self.assertLess(cover.distance(header),1e-5)
if __name__=='__main__':unittest.main()
