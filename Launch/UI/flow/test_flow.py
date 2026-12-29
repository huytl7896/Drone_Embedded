import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from bridge import ImageFlow, msp2, crc8
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from transport import flow_status

class FlowTests(unittest.TestCase):
    def texture(self):
        rng=np.random.default_rng(123)
        return cv2.GaussianBlur(rng.integers(0,256,(160,160),dtype=np.uint8),(3,3),0)

    def test_known_translation_scale_sign_and_residual(self):
        image=self.texture(); f=160/(2*math.tan(math.radians(42)/2))
        tracker=ImageFlow();tracker.process(image,0,math.radians(42))
        sums=np.zeros(2)
        for n in range(1,21):
            moved=cv2.warpAffine(image,np.float32([[1,0,-.3*n],[0,1,.4*n]]),(160,160),borderMode=cv2.BORDER_REFLECT)
            quality,x,y=tracker.process(moved,n*.02,math.radians(42));sums += [x,y]
            self.assertGreater(quality,150)
        np.testing.assert_allclose(sums,np.array([-6,8])/f*200,atol=1.)

    def test_rotation_about_center_does_not_look_like_translation(self):
        image=self.texture(); tracker=ImageFlow();tracker.process(image,0,.733)
        target=cv2.warpAffine(image,cv2.getRotationMatrix2D((79.5,79.5),2,1),(160,160))
        q,x,y=tracker.process(target,.02,.733)
        self.assertGreater(q,100);self.assertEqual((x,y),(0,0))

    def test_texture_loss_and_stale_frame_are_invalid(self):
        t=ImageFlow();im=np.zeros((160,160),np.uint8)
        self.assertEqual(t.process(im,0,.733),(0,0,0))
        self.assertEqual(t.process(im,.02,.733),(0,0,0))
        self.assertEqual(t.process(self.texture(),1,.733),(0,0,0))

    def test_msp_crc_known_vector(self):
        self.assertEqual(crc8(b'123456789'),0xBC)
        msg=msp2(0x1F01,b'\xff\xe8\x03\x00\x00')
        self.assertEqual(msg[:8],bytes.fromhex('24583c00011f0500'))
        self.assertEqual(crc8(msg[3:]),0)

    def test_stale_health_never_enables_flow(self):
        import json,time
        data=dict(updated=time.time()-1,frame_age=0,uart_connected=True,
            range_m=1.,quality=255,drop_range=False,drop_flow=False)
        with patch.object(Path,'read_text',return_value=json.dumps(data)):
            self.assertFalse(flow_status()['range_ready'])
            self.assertFalse(flow_status()['flow_ready'])

    def test_takeoff_range_valid_below_flow_minimum(self):
        import json,time
        data=dict(updated=time.time(),frame_age=0,uart_connected=True,
            range_m=.04,quality=255,drop_range=False,drop_flow=False)
        with patch.object(Path,'read_text',return_value=json.dumps(data)):
            self.assertTrue(flow_status()['range_ready'])
            self.assertFalse(flow_status()['flow_ready'])

if __name__=='__main__':unittest.main()
