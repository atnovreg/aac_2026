from concurrent.futures import Future, ProcessPoolExecutor
import math
from importlib.util import find_spec
from multiprocessing import get_context
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from control.acados_mpcc.ros_shadow import Shadow, speed_setpoint
from control.acados_mpcc.track import Track
from navigation.localization3d.soft_runtime import SoftProfile
from system.f1tenth.workspace import find_workspace


def circle(width=.75):
    radius = 12.
    yaw = np.linspace(0., math.tau, 240, endpoint=False)
    xy = radius * np.column_stack((np.sin(yaw), 1. - np.cos(yaw)))
    return Track(radius * yaw, xy, np.full(yaw.size, width),
                 np.full(yaw.size, 1.2 * width), math.tau * radius)


class IndoorDirectionTest(unittest.TestCase):
    def load_planner(self):
        self.assertIsNotNone(find_spec("control.acados_mpcc.indoor_start"))
        from control.acados_mpcc import indoor_start
        return indoor_start

    def test_other_direction_reuses_the_same_asymmetric_corridor(self):
        track = circle()
        self.assertTrue(hasattr(track, "reversed"))
        opposite = track.reversed()
        ref = opposite.reference(np.array([0., .25, opposite.length - .1]))
        original = track.reference(np.array([0., -.25, .1]))
        np.testing.assert_allclose(ref["center"], original["center"], atol=1e-10)
        np.testing.assert_allclose(ref["tangent"], -original["tangent"], atol=1e-10)
        np.testing.assert_allclose(ref["curvature"], -original["curvature"], atol=1e-10)
        np.testing.assert_allclose(ref["width_left"], .9)
        np.testing.assert_allclose(ref["width_right"], .75)

    def test_other_direction_keeps_the_same_physical_preferred_region(self):
        profile = SoftProfile([0., 1., 3.], 5., [-.1, -.2, -.3], [.4, .5, .6],
                              [.12, .13, .14], [.15, .16, .17])
        self.assertTrue(hasattr(profile, "reversed"))
        np.testing.assert_allclose(profile.reversed().at([0., 4., 2.]),
                                   [[-.4, .1, .15, .12], [-.5, .2, .16, .13],
                                    [-.6, .3, .17, .14]])

    def test_forward_arc_can_join_the_opposite_direction_from_134_degrees(self):
        track = circle()
        state = np.array([0., 0., math.radians(134.), 0., 0., 0., 0.])
        direction, arc = self.load_planner().find_merge(track, state, .335, .30)
        self.assertEqual(direction, -1)
        self.assertGreater(arc.steering, 0.)
        self.assertGreater(arc.handoff, 0)
        self.assertEqual(arc.match(arc.poses[0]), 0)
        self.assertEqual(arc.match(arc.poses[arc.handoff]), arc.handoff)
        off_arc = arc.poses[1] + [0., .12, 0.]
        with self.assertRaises(ValueError):
            arc.match(off_arc)

    def test_corridor_too_narrow_for_the_arc_stays_stopped(self):
        state = np.array([0., 0., math.radians(134.), 0., 0., 0., 0.])
        self.assertIsNone(self.load_planner().find_merge(circle(.075), state, .335, .30))

    def test_direction_remains_locked_through_an_autonomous_run(self):
        track = circle()
        route = self.load_planner().IndoorStart(track, None, .335, .3, .25)
        state = np.zeros(7)
        self.assertEqual(route.update(state, "stop"), (1, None))
        state[2] = math.pi
        with self.assertRaises(ValueError):
            route.update(state, "auto")
        self.assertEqual(route.direction, 1)
        self.assertEqual(route.update(state, "stop"), (-1, None))

    def test_abandoned_merge_is_detached_when_autonomous_session_ends(self):
        route = self.load_planner().IndoorStart(circle(), None, .335, .3, .25)
        pending = Future()
        route.pending = pending
        route.pose = np.array([0., 0., 1.2])
        state = np.zeros(7)
        self.assertEqual(route.update(state, "stop"), (1, None))
        self.assertEqual(route.update(state, "auto"), (1, None))
        self.assertEqual(route.update(state, "stop"), (1, None))
        self.assertIsNone(route.pending)
        self.assertTrue(pending.cancelled())

    def test_feedback_clock_rewind_clears_the_direction_and_recovers(self):
        route = self.load_planner().IndoorStart(circle(), None, .335, .3, .25)
        self.assertTrue(hasattr(route, "accept_feedback"))
        route.accept_feedback(1_000_000_000, 1_100_000_000)
        state = np.zeros(7)
        route.update(state, "stop")
        with self.assertRaises(ValueError):
            route.accept_feedback(400_000_000, 500_000_000)
        self.assertIsNone(route.direction)
        route.accept_feedback(500_000_000, 600_000_000)
        with self.assertRaises(ValueError):
            route.accept_feedback(500_000_000, 620_000_000)

    def test_stalled_merge_latches_stop_until_the_autonomous_session_ends(self):
        indoor_start = self.load_planner()
        track = circle()
        route = indoor_start.IndoorStart(track, None, .335, .3, .25)
        state = np.array([0., 0., math.radians(134.), 0., 0., 0., 0.])
        route.direction, route.arc = indoor_start.find_merge(track, state, .335, .30)
        self.assertEqual(route.update(state, "auto", now=1.), (-1, (.25, route.arc.steering)))
        with self.assertRaises(ValueError):
            route.update(state, "auto", now=2.3)
        state[:3] = route.arc.poses[3]
        with self.assertRaises(ValueError):
            route.update(state, "auto", now=2.4)
        state[2], state[6] = math.pi, 0.
        self.assertEqual(route.update(state, "stop", now=2.5), (-1, None))

    def test_localization_jump_cannot_skip_to_the_merge_handoff(self):
        indoor_start = self.load_planner()
        track = circle()
        route = indoor_start.IndoorStart(track, None, .335, .3, .25)
        state = np.array([0., 0., math.radians(134.), 0., 0., 0., 0.])
        route.direction, route.arc = indoor_start.find_merge(track, state, .335, .30)
        route.update(state, "auto", now=1.)
        state[:3] = route.arc.poses[route.arc.handoff]
        with self.assertRaises(ValueError):
            route.update(state, "auto", now=1.1)

    def test_opposite_solver_can_launch_forward_using_original_progress_topic(self):
        self.assertTrue(hasattr(Track, "reversed"))
        path = find_workspace(__file__) / "tracks/indoor_final_cleaned_mincurv_asymmetric/track.csv"
        with TemporaryDirectory() as build:
            shadow = Shadow(path, build, speed_limit=2.2, direction=-1)
            track = Track.from_csv(path)
            s = float(track.s[np.abs(track.reference(track.s)["curvature"]).argmin()])
            ref = track.reference(s)
            state = [*ref["center"], ref["yaw"] + math.pi, 0., 0., 0., s]
            header = SimpleNamespace(frame_id="indoor_map", stamp=SimpleNamespace(sec=1, nanosec=0))
            shadow.update(SimpleNamespace(header=header, state=state), 1_100_000_000, "indoor_map")
            prediction = shadow.controller.prediction
            speed, _ = speed_setpoint(prediction, .02, shadow.previous[1], 2.2)
            self.assertGreater(speed, 0.)
            self.assertAlmostEqual(prediction[0, 6], (-s) % track.length, places=6)
            self.assertGreater(prediction[-1, 6], prediction[0, 6])
            self.assertGreater(float(np.dot(prediction[-1, :2] - ref["center"], -ref["tangent"])), 0.)

    def test_worker_plans_once_and_releases_the_opposite_solver_after_merging(self):
        indoor_start = self.load_planner()
        path = find_workspace(__file__) / "tracks/indoor_final_cleaned_mincurv_asymmetric/track.csv"
        with TemporaryDirectory() as build, ProcessPoolExecutor(
                max_workers=1, mp_context=get_context("spawn")) as executor:
            original = Shadow(path, Path(build) / "original", speed_limit=2.2)
            opposite = Shadow(path, Path(build) / "opposite", speed_limit=2.2, direction=-1)
            track = original.track
            route = indoor_start.IndoorStart(track, executor, .335, .30, .25)
            self.assertTrue(hasattr(opposite, "preview_merge"))
            header = SimpleNamespace(frame_id="indoor_map", stamp=SimpleNamespace(sec=1, nanosec=0))
            at_seam = track.reference(0.)
            blocked = np.array([*at_seam["center"], at_seam["yaw"] + math.radians(134.), 0., 0., 0., 0.])
            _, rejected_arc = indoor_start.find_merge(track, blocked, .335, .30)
            with self.assertRaises(ValueError):
                opposite.preview_merge(SimpleNamespace(header=header, state=blocked), 1_100_000_000,
                                       "indoor_map", rejected_arc, .25)
            self.assertIsNone(opposite.stamp)
            s = 5.
            ref = track.reference(s)
            state = np.array([*ref["center"], ref["yaw"] + math.radians(134.), 0., 0., 0., s])
            with self.assertRaises(ValueError):
                route.update(state, "stop")
            direction, plan = route.pending.result(timeout=10.)
            self.assertEqual(direction, -1)
            opposite.preview_merge(SimpleNamespace(header=header, state=state), 1_100_000_000,
                                   "indoor_map", plan, .25)
            self.assertIsNone(opposite.controller.prediction)
            self.assertEqual(route.update(state, "stop"), (-1, (.25, plan.steering)))
            for index, pose in enumerate(plan.poses[1:plan.handoff + 1], 1):
                state[:3] = pose
                state[3] = .25
                state[6] = track.project(pose[:2], state[6])
                command = None if index == plan.handoff else (.25, plan.steering)
                self.assertEqual(route.update(state, "auto", now=1. + .08 * index), (-1, command))
                self.assertIsNone(route.pending)
            opposite.seed_merge_handoff(1_000_000_000, plan.steering, state[3])
            opposite.update(SimpleNamespace(header=header, state=state), 1_100_000_000, "indoor_map")
            speed, _ = speed_setpoint(opposite.controller.prediction, .02, opposite.previous[1], 2.2)
            self.assertGreater(speed, 0.)
            self.assertIsNone(original.controller.prediction)
