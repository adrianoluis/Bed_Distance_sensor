"""Tests for BDSENSOR_TWIST_CALIBRATE. See test_collision.py for the stubs."""
import types
import unittest
from unittest import mock

import test_collision as sim

START, END, FIXED = 30., 320., 175.
COMMAND = 'BDSENSOR_TWIST_CALIBRATE'


def uneven(x, y):
    """A bed that is 0.2mm lower in the middle, with a ridge at the front."""
    return (((y - 175.) / 150.) ** 2 * .2 + (x - 175.) * .0002
            + (.05 if 90. < y < 120. else 0.))


def tilted(x, y):
    """The sensor reads up to 0.15mm too far, more so towards the back."""
    return y * .0005


class TwistTests(unittest.TestCase):
    def setUp(self):
        self.p = p = sim.Printer(True)
        self.twist = p.objects['axis_twist_compensation'] = \
            types.SimpleNamespace(
                speed=50., horizontal_move_z=5.,
                calibrate_start_x=START, calibrate_end_x=END,
                calibrate_y=FIXED, z_compensations=[],
                compensation_start_x=None, compensation_end_x=None,
                calibrate_start_y=START, calibrate_end_y=END,
                calibrate_x=FIXED, zy_compensations=[],
                compensation_start_y=None, compensation_end_y=None)
        self.saved = {}
        p.objects['configfile'] = types.SimpleNamespace(
            set=lambda section, key, value:
                self.saved.__setitem__((section, key), value))
        p.g28()
        p.probing.clear()

    def points(self, count=5):
        return [START + i * (END - START) / (count - 1) for i in range(count)]

    def expected(self, errors):
        mean = sum(errors) / len(errors)
        return [e - mean for e in errors]

    def assertClose(self, got, expected, delta=.01):
        self.assertEqual(len(got), len(expected))
        for g, e in zip(got, expected):
            self.assertAlmostEqual(g, e, delta=delta)

    def assertSafe(self, z_error):
        """Lifted, out of contact mode, and Z still means the same."""
        self.assertGreaterEqual(self.p.bed.nozzle, 4.)
        self.assertEqual(self.p.sensor.homing, 0)
        self.assertEqual(self.p.sensor.collision_homing, 1)
        self.assertFalse(self.p.bed.raw_mode)
        self.assertAlmostEqual(self.p.z_error(), z_error, places=6)

    def assertRefused(self, message, **params):
        z_error = self.p.z_error()
        with self.assertRaisesRegex(sim.CommandError, message):
            self.p.command(COMMAND, **params)
        self.assertEqual(self.saved, {})
        self.assertEqual(self.twist.zy_compensations, [])
        self.assertSafe(z_error)

    def test_measures_tilt_and_ignores_the_bed_shape(self):
        self.p.bed.surface, self.p.bed.tilt = uneven, tilted
        z_error = self.p.z_error()
        self.p.command(COMMAND, AXIS='Y')
        self.assertClose(self.twist.zy_compensations, self.expected(
            [tilted(FIXED, y - sim.Y_OFFSET) for y in self.points()]))
        self.assertSafe(z_error)

    def test_uneven_bed_without_tilt_needs_no_correction(self):
        self.p.bed.surface = uneven
        self.p.command(COMMAND, AXIS='Y')
        self.assertClose(self.twist.zy_compensations, [0.] * 5)

    def test_x_axis(self):
        self.p.bed.surface = uneven
        self.p.bed.tilt = lambda x, y: x * -.0004
        self.p.command(COMMAND, POINTS=4)
        self.assertClose(self.twist.z_compensations, self.expected(
            [x * -.0004 for x in self.points(4)]))
        self.assertEqual(self.twist.zy_compensations, [])

    def test_result_is_saved_where_klipper_reads_it(self):
        self.p.bed.tilt = tilted
        self.p.command(COMMAND, AXIS='Y')
        self.assertEqual(self.twist.compensation_start_y, START)
        self.assertEqual(self.twist.compensation_end_y, END)
        section = 'axis_twist_compensation'
        self.assertEqual(set(self.saved), {
            (section, 'zy_compensations'), (section, 'compensation_start_y'),
            (section, 'compensation_end_y')})
        self.assertEqual(float(self.saved[section, 'compensation_end_y']), END)
        self.assertClose(
            [float(v) for v in
             self.saved[section, 'zy_compensations'].split(',')],
            self.twist.zy_compensations, .00001)

    def test_only_touches_slowly_and_from_above_sensor_range(self):
        heights = []
        probing_move = self.p.probing_move

        def spy(*args):
            heights.append(self.p.bed.nozzle)
            return probing_move(*args)
        self.p.probing_move = spy
        self.p.command(COMMAND, AXIS='Y', POINTS=3, SAMPLES=2)
        # three points and the first one again, two touches each
        self.assertEqual(self.p.probing, [('contact', sim.CONTACT_SPEED)] * 8)
        self.assertGreater(min(heights), 4.)

    def test_moves_across_the_bed_only_when_lifted(self):
        manual_move = self.p.bed.manual_move

        def spy(coord, speed):
            if coord[0] is not None or coord[1] is not None:
                self.assertGreater(self.p.bed.nozzle, 4.)
                self.assertTrue(len(coord) < 3 or coord[2] is None)
            manual_move(coord, speed)
        self.p.bed.manual_move = spy
        self.p.command(COMMAND, AXIS='Y')

    def test_stops_when_the_bed_is_lower_than_the_sensor_says(self):
        self.p.bed.tilt = lambda x, y: -.8
        z_error = self.p.z_error()
        self.p.bed.surface = lambda x, y: -1. if y == START else 0.
        with self.assertRaisesRegex(sim.CommandError, "No trigger"):
            self.p.command(COMMAND, AXIS='Y')
        self.assertEqual(len(self.p.probing), 1)
        self.assertEqual(self.saved, {})
        self.assertSafe(z_error)

    def test_downward_travel_is_limited(self):
        targets = []
        self.p.probing_move = lambda sensor, pos, speed: (
            targets.append(pos[2]), self.p.bed.manual_move(
                [None, None, pos[2]], speed), self.fail_probe())
        self.assertRefused("No trigger", AXIS='Y')
        self.assertEqual(len(targets), 1)
        self.assertAlmostEqual(targets[0], sim.Z_OFFSET - .5, delta=.02)

    def fail_probe(self):
        raise sim.CommandError("No trigger on probe after full movement")

    def test_aborts_when_touches_do_not_repeat(self):
        self.p.bed.surface = lambda x, y: .04 * len(self.p.probing)
        self.assertRefused("not repeatable", AXIS='Y')
        self.assertEqual(len(self.p.probing), 3 + sim.BD.TWIST_RETRIES)

    def test_ignores_touches_that_triggered_too_early(self):
        # In the air or on filament, so always too high
        self.p.bed.tilt = tilted
        probing_move = self.p.probing_move

        def early(*args):
            count = len(self.p.probing)
            with mock.patch.object(sim, 'OVERTRAVEL',
                                   -.27 if count % 4 == 1 else .05):
                return probing_move(*args)
        self.p.probing_move = early
        self.p.command(COMMAND, AXIS='Y')
        self.assertGreater(len(self.p.probing), 18)
        self.assertClose(self.twist.zy_compensations, self.expected(
            [tilted(FIXED, y - sim.Y_OFFSET) for y in self.points()]))

    def test_aborts_when_triggered_in_the_air(self):
        overtravel = mock.patch.object(sim, 'OVERTRAVEL', -.8)
        with overtravel:
            self.assertRefused("in the air", AXIS='Y')

    def test_aborts_when_the_first_point_drifted(self):
        self.p.bed.tilt = lambda x, y: .02 * (len(self.p.probing) // 3)
        self.assertRefused("drifted", AXIS='Y')

    def test_aborts_when_the_reading_never_changes(self):
        i2c = self.p.bed.i2c
        self.p.sensor.I2C_BD_send = lambda cmd, data=0: (
            200 if self.p.bed.raw_mode and cmd == sim.BD.CMD_READ_DATA
            else i2c(cmd, data))
        self.assertRefused("did not leave the bed", AXIS='Y')

    def test_aborts_when_the_sensor_is_out_of_range(self):
        self.p.bed.tilt = lambda x, y: 3.
        self.assertRefused("out of range", AXIS='Y')
        self.assertEqual(self.p.probing, [])

    def test_refuses_without_what_it_needs(self):
        self.assertRefused("AXIS", AXIS='Z')
        self.p.bed.homed = 'xy'
        self.assertRefused("home", AXIS='Y')
        self.p.bed.homed = 'xyz'
        self.p.sensor.switch_mode = 0
        self.assertRefused("firmware", AXIS='Y')
        self.p.sensor.switch_mode = 1
        self.p.sensor.adjust_range = 3
        self.assertRefused("REAL_TIME_HEIGHT", AXIS='Y')
        self.p.sensor.adjust_range = 0
        self.twist.calibrate_x = None
        self.assertRefused("calibrate_x", AXIS='Y')
        self.p.sensor.endstop_pin_num = 'PB2'
        self.assertRefused("endstop_pin", AXIS='Y')
        self.p.sensor.endstop_pin_num = self.p.sensor.sda_pin_num
        self.p.objects['axis_twist_compensation'] = None
        self.assertRefused("axis_twist_compensation", AXIS='Y')
        self.assertEqual(self.p.probing, [])

    def test_probing_afterwards_does_not_touch(self):
        self.p.command(COMMAND, AXIS='Y')
        self.p.probing.clear()
        self.p.command('PROBE')
        self.assertEqual([kind for kind, _ in self.p.probing],
                         ['contactless'])


if __name__ == '__main__':
    unittest.main()
