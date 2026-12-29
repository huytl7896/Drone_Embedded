"""Verify Mode 2 behavior without opening a display or sending RC commands."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from app import FlightDesk, Pad


class Mode2Tests(unittest.TestCase):
    def pad(self):
        return SimpleNamespace(x=0, y=0,
                               geometry=lambda: (0, 0, 100), draw=Mock(), command=Mock())

    def test_left_up_commands_climb_and_release_returns_hold(self):
        pad = self.pad()
        Pad.drag(pad, SimpleNamespace(x=0, y=-100))
        pad.command.assert_called_with(0, -1)
        Pad.reset(pad)
        pad.command.assert_called_with(0, 0)
        self.assertEqual(round(1500-pad.y*500), 1500)

    def test_left_release_centers_vertical_and_yaw(self):
        pad = self.pad()
        Pad.drag(pad, SimpleNamespace(x=-50, y=-40))
        Pad.reset(pad)
        pad.command.assert_called_with(0, 0)

    def test_right_stick_centers_both_axes(self):
        pad = self.pad()
        Pad.drag(pad, SimpleNamespace(x=50, y=-50))
        self.assertEqual((pad.x, pad.y), (.5, -.5))
        Pad.reset(pad)
        pad.command.assert_called_with(0, 0)

    def test_right_stick_speed_modes_use_full_range_without_changing_neutral(self):
        for speed, span in (('Precision', 200), ('Normal', 350), ('Fast', 500)):
            app = SimpleNamespace(move_speed=SimpleNamespace(get=lambda s=speed: s), send=Mock())
            FlightDesk.tilt(app, 1, -1)
            app.send.assert_called_with(roll=1500+span, pitch=1500+span)
            FlightDesk.tilt(app, 0, 0)
            app.send.assert_called_with(roll=1500, pitch=1500)

    def test_throttle_slider_updates_left_stick(self):
        app = SimpleNamespace(actual_armed=True, left_pad=SimpleNamespace(x=-.3, show=Mock()),
                              send=Mock())
        FlightDesk.set_throttle(app, 1750)
        app.left_pad.show.assert_called_with(-.3, -.5)
        app.send.assert_called_once_with(throttle=1750)

    def test_disarmed_vertical_input_keeps_motor_throttle_at_idle(self):
        app = SimpleNamespace(actual_armed=False, connected=True,
                              left_pad=SimpleNamespace(x=0, show=Mock()),
                              throttle=SimpleNamespace(set=Mock()), send=Mock(), say=Mock())
        FlightDesk.set_throttle(app, 1500)
        app.throttle.set.assert_called_with(1500, notify=False)
        app.left_pad.show.assert_called_with(0, 0)
        app.send.assert_called_with(throttle=1000)

    def test_keyboard_uses_left_wasd_and_right_arrows(self):
        app = SimpleNamespace(keys={'d', 'up'}, throttle=SimpleNamespace(value=1600),
                              left_pad=SimpleNamespace(show=Mock(), dragging=False),
                              tilt_pad=SimpleNamespace(show=Mock(), dragging=False), tilt=Mock(), send=Mock(), left_stick=Mock())
        FlightDesk.keyboard_axes(app)
        app.tilt.assert_called_with(0, -.7)
        app.left_stick.assert_called_with(.35, 0)
        yaw, throttle_y = app.left_pad.show.call_args.args
        self.assertAlmostEqual(yaw, .35)
        self.assertAlmostEqual(throttle_y, 0)

    def test_vertical_keyboard_does_not_cancel_mouse_horizontal_input(self):
        app = SimpleNamespace(keys={'w'},
            left_pad=SimpleNamespace(show=Mock(), dragging=False),
            tilt_pad=SimpleNamespace(show=Mock(), dragging=True),
            tilt=Mock(), left_stick=Mock())
        FlightDesk.keyboard_axes(app)
        app.tilt.assert_not_called()
        app.tilt_pad.show.assert_not_called()
        app.left_stick.assert_called_with(0, -.6)

    def test_x11_auto_repeat_does_not_insert_neutral(self):
        app = SimpleNamespace(keys={'up'}, pending_key_releases={},
            after=Mock(return_value='timer'), after_cancel=Mock(), keyboard_axes=Mock())
        FlightDesk.key_up(app, SimpleNamespace(keysym='Up'))
        self.assertIn('up', app.keys)
        app.keyboard_axes.assert_not_called()
        FlightDesk.key_down(app, SimpleNamespace(keysym='Up'))
        app.after_cancel.assert_called_with('timer')
        self.assertEqual(app.keys, {'up'})
        self.assertEqual(app.pending_key_releases, {})
        FlightDesk.release_key(app, 'up')
        self.assertEqual(app.keys, set())
        app.keyboard_axes.assert_called_with({'right'})


if __name__ == '__main__':
    unittest.main()
