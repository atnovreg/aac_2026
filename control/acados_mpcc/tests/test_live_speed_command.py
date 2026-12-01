from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from control.acados_mpcc.ros_shadow import Shadow, speed_setpoint
from control.acados_mpcc.model import configured_rk4
from control.acados_mpcc.simulation import assess_pose
from system.f1tenth.workspace import find_workspace


class SpeedSetpointTest(unittest.TestCase):
    def test_uses_predicted_speed_and_bounded_steering(self):
        prediction = np.zeros((8, 10))
        prediction[:, 3] = [1., 1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7]
        self.assertAlmostEqual(speed_setpoint(prediction, .02, -.15, 2.2)[0], 1.5)
        self.assertEqual(speed_setpoint(prediction, .02, -.4, 2.2)[1], -.3)
        prediction[:, 3] = 4.
        self.assertEqual(speed_setpoint(prediction, .02, 0., 2.2)[0], 2.2)

    def test_launch_uses_first_reachable_speed_above_motor_deadband(self):
        prediction = np.zeros((31, 10))
        prediction[:, 3] = np.arange(31) * .025
        speed, _ = speed_setpoint(prediction, .02, .03, 2.2, .2373)
        self.assertAlmostEqual(speed, .25)
        prediction[7, 3] = .10  # Slowing in the next few stages.
        self.assertEqual(speed_setpoint(prediction, .02, .03, 2.2, .2373), (0., 0.))
        prediction[:, 3] = np.arange(31) * .01  # Only reachable well beyond this command.
        self.assertEqual(speed_setpoint(prediction, .02, .03, 2.2, .2373), (0., 0.))


class HardwareLimitedPredictionTest(unittest.TestCase):
    def test_prediction_allows_speed_above_the_former_indoor_cap(self):
        track = find_workspace(__file__) / "tracks/indoor_final_cleaned_mincurv_asymmetric/track.csv"
        with TemporaryDirectory() as build:
            solver = Shadow(track, build, speed_limit=2.6)
            self.assertGreaterEqual(solver.upper[3], 2.6)


class IndoorStandingStartTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build = TemporaryDirectory()
        cls.addClassCleanup(build.cleanup)
        track = find_workspace(__file__) / "tracks/indoor_final_cleaned_mincurv_asymmetric/track.csv"
        cls.shadow = Shadow(track, build.name, speed_limit=2.2)

    def setUp(self):
        self.shadow.reset()
        self.stamp = (self.shadow.stamp or 1_000_000_000) + 100_000_000

    def state(self, s, vx=0., yaw_error=0., offset=0.):
        ref = self.shadow.track.reference(s)
        tx, ty = ref["tangent"]
        return np.r_[ref["center"] + offset * np.array([-ty, tx]),
                     ref["yaw"] + yaw_error, vx, 0., 0., s]

    def request(self, state, age_ns=0):
        sec, ns = divmod(self.stamp, 1_000_000_000)
        header = SimpleNamespace(frame_id="indoor_map", stamp=SimpleNamespace(sec=sec, nanosec=ns))
        now = self.stamp + age_ns
        self.stamp += 100_000_000
        self.shadow.update(SimpleNamespace(header=header, state=state), now, "indoor_map")
        return speed_setpoint(self.shadow.controller.prediction, self.shadow.controller.config["dt"],
                              self.shadow.previous[1], 2.2, 900. / 3793.)

    def test_warm_start_uses_elapsed_measurement_time(self):
        self.request(self.state(5., 1.))
        controller = self.shadow.controller
        with patch.object(controller, "shift_prediction", wraps=controller.shift_prediction) as shift:
            self.request(self.state(5.1, 1.))
        shift.assert_called_once_with(5)

    def test_straight_corner_and_lap_seam_from_rest(self):
        track = self.shadow.track
        curvature = np.abs(track.reference(track.s)["curvature"])
        for s in (track.s[curvature.argmin()], track.s[curvature.argmax()], track.length - .03):
            with self.subTest(s=s):
                self.shadow.reset()
                speed, steer = self.request(self.state(s))
                self.assertGreaterEqual(speed * 3793., 900.)
                self.assertLessEqual(speed, 2.2)
                self.assertLessEqual(abs(steer), .30)
                path = self.shadow.controller.prediction
                self.assertAlmostEqual(path[0, 3], 0., places=6)
                self.assertGreater(path[-1, 6], s)
                for row in path:
                    _, _, violation = assess_pose(track, row, row[6], 0.)
                    self.assertLessEqual(violation, self.shadow.tolerance)

    def test_waiting_at_rest_does_not_accumulate_throttle_and_accepts_velocity_noise(self):
        first = self.request(self.state(5.))
        self.assertGreater(first[0], 0.)
        for vx in (0., -.026, .027, 0.):
            np.testing.assert_allclose(self.request(self.state(5., vx)), first, atol=.005)
        moving, _ = self.request(self.state(5.01, .15))
        self.assertGreater(moving, .15)

    def test_cold_start_hands_over_to_rolling_control_on_a_bend_and_across_lap_seam(self):
        track = self.shadow.track
        for s in (1., track.length - .03):
            with self.subTest(s=s):
                self.shadow.reset()
                state = self.state(s)
                for _ in range(8):
                    speed, steer = self.request(state)
                    self.assertGreater(speed, 0.)
                    # Independent kinematic velocity-servo stand-in, 10 Hz feedback.
                    vx = state[3] + np.clip(speed - state[3], -.2, .2)
                    mean = (vx + state[3]) / 2
                    rate = mean * np.tan(steer) / .335
                    heading = state[2] + .05 * rate
                    state[:2] += .1 * mean * np.array([np.cos(heading), np.sin(heading)])
                    state[2] += .1 * rate
                    state[3], state[5] = vx, rate
                    state[6], _, violation = assess_pose(track, state, state[6], 0.)
                    self.assertLessEqual(violation, self.shadow.tolerance)
                self.assertGreater(state[3], 1.)

    def test_launch_projections_match_scalar_track_projection_at_the_lap_seam(self):
        track = self.shadow.track
        s = np.linspace(track.length - .5, track.length + .7, 60)
        xy = np.array([self.state(p, offset=.2)[:2] for p in s])
        guesses = s + .15
        expected = [track.project(point, guess) for point, guess in zip(xy, guesses)]
        np.testing.assert_allclose(track.project_near(xy, guesses), expected, atol=2e-5, rtol=0.)

    def test_wrong_heading_reverse_off_track_and_stale_measurements_stop_the_launch(self):
        track = self.shadow.track
        outside = track.reference(5.)["width_left"] + .15
        for state, age in ((self.state(5., yaw_error=np.deg2rad(134)), 0),
                           (self.state(5., vx=-.12), 0),
                           (self.state(5., offset=outside), 0),
                           (self.state(5.), 600_000_000)):
            with self.subTest(state=state, age=age), self.assertRaises(ValueError):
                self.request(state, age)
            self.assertIsNone(self.shadow.controller.prediction)
            np.testing.assert_array_equal(self.shadow.previous, 0.)

    def test_accepted_launch_stays_inside_after_integrating_from_measured_heading(self):
        s = 13.3
        state = self.state(s, yaw_error=np.deg2rad(35))
        try:
            speed, _ = self.request(state)
        except ValueError as exc:
            self.assertIn("corridor", str(exc))
            return
        if speed > 0.:
            for stage in self.shadow.controller.prediction[1:]:
                state = configured_rk4(state, stage[7:10], self.shadow.controller.config)
                _, _, violation = assess_pose(self.shadow.track, state, state[6], 0.)
                self.assertLessEqual(violation, self.shadow.tolerance)
