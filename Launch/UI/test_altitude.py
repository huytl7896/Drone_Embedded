"""Altitude control must preserve tilt input and never request position hold."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
from transport import channels_for, ModeRange
from app import FlightDesk

class AltitudeTests(unittest.TestCase):
    def test_altitude_aux_is_independent_of_position_aux(self):
        ranges=[ModeRange(0,0,1800,2100),ModeRange(1,1,1800,2100),
                ModeRange(3,2,1800,2100),ModeRange(11,3,1800,2100)]
        rc=channels_for(1700,1600,1500,1600,[0,1,3,2],ranges,
                        armed=True,angle=True,altitude_hold=True,position_hold=False)
        self.assertEqual(rc[:4],[1700,1600,1600,1500])
        self.assertGreaterEqual(rc[6],1800)
        self.assertLess(rc[7],1800)

    def test_mode_selection_requests_altitude_without_position(self):
        app=SimpleNamespace(flight_mode=SimpleNamespace(get=lambda:'Altitude'),
             angle_var=Mock(),neutral=Mock(),send=Mock(),mode_help=Mock(),say=Mock())
        FlightDesk.set_angle(app)
        app.send.assert_called_once_with(angle=True,altitude_hold=True,position_hold=False)
        self.assertIn('drift',app.mode_help.configure.call_args.kwargs['text'])


class SharedModeTests(unittest.TestCase):
    def ui(self, mode, altitude_ready=True, position_ready=True):
        return SimpleNamespace(arm_btn=Mock(),angle_btn=Mock(),arm_aux=1,
            sim_available=True,has_altitude_hold=True,has_position_hold=True,
            altitude_ready=altitude_ready,gps_ready=position_ready,
            flight_mode=SimpleNamespace(get=lambda:mode),actual_armed=False,requested_arm=False)

    def test_altitude_can_arm_without_flow_readiness(self):
        app=self.ui('Altitude',position_ready=False)
        FlightDesk.enable_controls(app,True)
        app.arm_btn.configure.assert_called_with(state='normal')

    def test_position_needs_its_sensor_but_can_arm_after_disarm(self):
        app=self.ui('Position',position_ready=False)
        FlightDesk.enable_controls(app,True)
        app.arm_btn.configure.assert_called_with(state='disabled')
        app.gps_ready=True
        FlightDesk.enable_controls(app,True)
        app.arm_btn.configure.assert_called_with(state='normal')
        app.angle_btn.configure.assert_called_with(state='normal')

    def test_switching_modes_changes_only_aux_requests(self):
        mode=SimpleNamespace(value='Altitude');mode.get=lambda:mode.value
        app=SimpleNamespace(flight_mode=mode,angle_var=Mock(),neutral=Mock(),
            send=Mock(),mode_help=Mock(),say=Mock())
        FlightDesk.set_angle(app)
        mode.value='Position';FlightDesk.set_angle(app)
        self.assertEqual([c.kwargs['position_hold'] for c in app.send.call_args_list],[False,True])
        self.assertTrue(all(c.kwargs['altitude_hold'] for c in app.send.call_args_list))

if __name__=='__main__':unittest.main()
