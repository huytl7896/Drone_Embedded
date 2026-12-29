import unittest
from queue import Queue
from landing import LandingAssistant
from transport import Controller

class LandingTests(unittest.TestCase):
    def sample(self, **overrides):
        return dict(range_ready=True,range_m_fc=.04,altitude=.01,attitude=(0,0),**overrides)

    def test_descent_keeps_arm_and_position_selection(self):
        p=LandingAssistant();p.start(0)
        v=p.apply(dict(armed=True,position_hold=True),1)
        self.assertTrue(v['armed']);self.assertTrue(v['position_hold'])
        self.assertEqual(v['throttle'],1200)

    def test_one_low_sample_or_unstable_descent_is_not_touchdown(self):
        p=LandingAssistant();p.start(0);p.observe(self.sample(),0)
        self.assertEqual(p.state,'DESCENDING')
        for i in range(10):
            s=self.sample();s['altitude']=1-i*.1;p.observe(s,i*.15)
        self.assertEqual(p.state,'DESCENDING')

    def test_touchdown_requests_idle_but_never_disarms(self):
        p=LandingAssistant();p.start(0)
        for i in range(9):p.observe(self.sample(),i*.15)
        self.assertEqual(p.state,'LANDED')
        v=p.apply(dict(armed=True,position_hold=True),2)
        self.assertTrue(v['armed']);self.assertFalse(v['position_hold'])
        self.assertFalse(v['altitude_hold']);self.assertEqual(v['throttle'],1000)

    def test_no_tof_never_guesses_touchdown_and_timeout_holds(self):
        p=LandingAssistant();p.start(0)
        for i in range(20):
            s=self.sample();s['range_ready']=False;p.observe(s,i)
        self.assertEqual(p.state,'DESCENDING')
        v=p.apply(dict(armed=True),61)
        self.assertEqual(p.state,'HOLD');self.assertEqual(v['throttle'],1500)
        self.assertTrue(v['armed'])

    def test_emergency_cancels_landing_and_needs_explicit_reset(self):
        c=Controller(Queue());c.actual_armed=True
        c.update(armed=True,land=True)
        self.assertEqual(c.landing.state,'DESCENDING')
        c.update(emergency_stop=True)
        self.assertTrue(c.emergency_latched);self.assertFalse(c.values['armed'])
        self.assertEqual(c.landing.state,'IDLE')
        c.update(armed=True,throttle=1800)
        self.assertFalse(c.values['armed'])
        c.update(reset_emergency=True)
        self.assertTrue(c.emergency_latched)
        c.actual_armed=False;c.update(reset_emergency=True)
        self.assertFalse(c.emergency_latched)
        self.assertFalse(c.values['armed'])

    def test_cancel_returns_manual_hold(self):
        c=Controller(Queue());c.actual_armed=True;c.update(armed=True,land=True)
        c.update(cancel_landing=True)
        self.assertEqual(c.landing.state,'IDLE');self.assertTrue(c.values['armed'])
        self.assertEqual(c.values['throttle'],1500)

class LandingUiTests(unittest.TestCase):
    def test_normal_disarm_does_not_cut_airborne_motors(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from app import FlightDesk
        app=SimpleNamespace(actual_armed=True,can_disarm=False,say=Mock(),send=Mock())
        FlightDesk.disarm(app)
        app.send.assert_not_called()
        self.assertIn('LAND',app.say.call_args.args[0])

    def test_manual_landing_allows_disarm_after_stick_centers(self):
        p=LandingAssistant()
        for i in range(9):
            p.observe(dict(flight_started=True,pilot_throttle=1200,range_ready=True,
                range_m_fc=.04,altitude=0,attitude=(0,0)),i*.15)
        self.assertTrue(p.touchdown)
        p.observe(dict(flight_started=True,pilot_throttle=1500,range_ready=True,
            range_m_fc=.04,altitude=0,attitude=(0,0)),1.4)
        self.assertTrue(p.touchdown)
        self.assertEqual(p.state,'IDLE')

if __name__=='__main__':unittest.main()
