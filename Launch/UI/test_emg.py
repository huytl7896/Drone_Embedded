import json
import unittest
from emg.features import GestureModel,parse_packet

class EmgTests(unittest.TestCase):
    def model(self):
        m=GestureModel()
        for label,values in [('NEUTRAL',(.03,.03)),('CLOSED FIST',(.8,.1)),('EXTENDED FINGERS',(.1,.8))]:
            m.capture(label,[values]*30)
        return m

    def test_official_udp_envelope_format(self):
        self.assertEqual(parse_packet(b'{"type":"emg","data":[0.2,0.6]}\r\n'),(.2,.6))

    def test_wrong_stream_nonfinite_or_malformed_rejected(self):
        for message in [{'type':'timeSeriesRaw','data':[[1,2]]},
                        {'type':'emg','data':[]},{'type':'emg','data':[float('nan')]},
                        {'type':'emg','data':[True]},{'type':'emg','data':[2]}]:
            with self.assertRaises(ValueError):parse_packet(json.dumps(message))
        with self.assertRaises(ValueError):parse_packet(b'invalid JSON')

    def test_no_pretrained_gesture_assumptions(self):
        m=GestureModel()
        self.assertEqual(m.predict((.8,.1),0)[0],'NEUTRAL')
        m.capture('NEUTRAL',[(.03,.03)]*20)
        self.assertEqual(m.predict((.8,.1),1)[0],'NEUTRAL')

    def test_separate_poses_and_transition_neutral(self):
        m=self.model()
        self.assertEqual(m.predict((.8,.1),0)[0],'NEUTRAL')
        self.assertEqual(m.predict((.8,.1),.3)[0],'CLOSED FIST')
        self.assertEqual(m.predict((.1,.8),.4)[0],'NEUTRAL')
        self.assertEqual(m.predict((.1,.8),.7)[0],'EXTENDED FINGERS')
        self.assertEqual(m.predict((.03,.03),.8)[0],'NEUTRAL')

    def test_stale_signal_never_latches_a_gesture(self):
        m=self.model();m.predict((.8,.1),0);m.predict((.8,.1),.3)
        self.assertEqual(m.predict((.8,.1),1,fresh=False)[0],'NEUTRAL')
        self.assertEqual(m.predict((.8,.1),1.1)[0],'NEUTRAL')

    def test_overlapping_calibration_is_rejected(self):
        m=GestureModel()
        for label in ['NEUTRAL','CLOSED FIST','EXTENDED FINGERS']:m.capture(label,[(.3,.3)]*20)
        self.assertFalse(m.centers)
        self.assertIn('overlap',m.error)

    def test_outlier_and_channel_change_neutral(self):
        m=self.model()
        self.assertEqual(m.predict((1,1),0)[0],'NEUTRAL')
        self.assertEqual(m.predict((.8,),1)[0],'NEUTRAL')
        m.capture('NEUTRAL',[(.01,)]*20)
        self.assertEqual(set(m.samples),{'NEUTRAL'})
        self.assertFalse(m.centers)

if __name__=='__main__':unittest.main()
