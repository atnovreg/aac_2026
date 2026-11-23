"""Select a forward lap direction and find a short, bounded launch maneuver."""
from dataclasses import dataclass
import math
from time import perf_counter

import numpy as np

from .ros_input import check_time


START_HEADING = math.pi / 4
MERGE_HEADING = math.pi / 6
STOPPED_SPEED = .05
ARC_STEP = .02


def heading_error(yaw, reference, direction):
    reverse_yaw = math.pi if direction == -1 else 0.
    return (yaw - reference - reverse_yaw + math.pi) % math.tau - math.pi


@dataclass(frozen=True)
class MergeArc:
    steering: float
    poses: np.ndarray
    handoff: int

    def match(self, pose):
        distances = np.linalg.norm(self.poses[:, :2] - pose[:2], axis=1)
        index = int(np.argmin(distances))
        yaw_error = abs(math.remainder(pose[2] - self.poses[index, 2], math.tau))
        if distances[index] > .045 or yaw_error > math.radians(8.):
            raise ValueError("Vehicle deviated from the planned merge")
        return index


def find_merge(track, state, wheelbase, steer_limit):
    """Check a fixed number of forward arcs, including a stopping reserve after handoff."""
    distances = ARC_STEP * np.arange(71)
    steer = steer_limit * np.array([-1., -.8, -.6, -.4, 0., .4, .6, .8, 1.])
    # The measured pose is at the midpoint between axles.
    beta = np.arctan(.5 * np.tan(steer))
    turns = (np.cos(beta) * np.tan(steer) / wheelbase)[:, None] * distances
    mean_heading = state[2] + beta[:, None] + turns / 2
    chord = distances * np.sinc(turns / math.tau)
    xy = state[:2] + chord[..., None] * np.stack((np.cos(mean_heading), np.sin(mean_heading)), axis=-1)
    yaw = state[2] + turns
    start_yaw = track.reference(state[6])["yaw"]
    seed = state[6] + math.cos(state[2] - start_yaw) * distances
    s = track.project_near(xy.reshape(-1, 2), np.tile(seed, len(steer))).reshape(turns.shape)
    reference = track.reference(s)
    delta = xy - reference["center"]
    tangent = reference["tangent"]
    offset = tangent[..., 0] * delta[..., 1] - tangent[..., 1] * delta[..., 0]
    safe = (offset >= -reference["width_right"] + .08) & (offset <= reference["width_left"] - .08)
    safe &= np.abs(s - state[6]) <= distances + .10
    prefix_safe = np.logical_and.accumulate(safe, axis=1)
    reserve = 9  # 0.18 m after the point at which the tracking controller takes over.
    preferred = 1 if math.cos(state[2] - start_yaw) >= 0. else -1
    for direction in (preferred, -preferred):
        aligned = np.abs(heading_error(yaw, reference["yaw"], direction)) <= MERGE_HEADING
        moving_along_track = direction * np.diff(s, prepend=state[6], axis=1) > 0.
        options = np.argwhere((aligned & moving_along_track)[:, :-reserve] & prefix_safe[:, reserve:])
        if options.size:
            arc, end = min(options, key=lambda pair: (pair[1], abs(steer[pair[0]])))
            poses = np.column_stack((xy[arc, :end + reserve + 1], yaw[arc, :end + reserve + 1]))
            return direction, MergeArc(float(steer[arc]), poses, int(end))
    return None


class IndoorStart:
    def __init__(self, track, executor, wheelbase, steering_limit, merge_speed):
        self.track = track
        self.executor = executor
        self.wheelbase = wheelbase
        self.steering_limit = steering_limit
        self.merge_speed = merge_speed
        self.stamp = self.clock = self.pending = None
        self.reset()

    def reset(self):
        if self.pending is not None:
            self.pending.cancel()
        self.direction = self.arc = self.pose = self.pending = None
        self.active = False
        self.merge_failed = False
        self.merge_started = self.last_progress = None
        self.furthest_sample = -1
        self.last_match = None

    def accept_feedback(self, stamp, now):
        rewound = self.clock is not None and now < self.clock
        self.clock = now
        if rewound:
            self.reset()
            self.stamp = None
            raise ValueError("Clock rewound; waiting for fresh drive feedback")
        check_time(stamp, now)
        if self.stamp is not None and stamp <= self.stamp:
            raise ValueError("Duplicate or out-of-order direction feedback")
        self.stamp = stamp

    def update(self, state, mode, *, now=None):
        """Return the latched reference and an optional low-speed command."""
        stopped = math.hypot(state[3], state[4]) <= STOPPED_SPEED
        if state[3] < -STOPPED_SPEED:
            raise ValueError("Autonomous rolling start requires forward motion")
        if mode == "auto":
            self.active = True
        elif self.active:
            if not stopped:
                raise ValueError("Wait for standstill before selecting another direction")
            self.reset()

        ref_yaw = self.track.reference(state[6])["yaw"]
        if not self.active:
            nearest = 1 if math.cos(state[2] - ref_yaw) >= 0. else -1
            if self.pose is not None and (np.linalg.norm(state[:2] - self.pose[:2]) > .025
                                          or abs(math.remainder(state[2] - self.pose[2], math.tau)) > .04):
                self.arc = None
                if self.pending is None:
                    self.pose = None
            if abs(heading_error(state[2], ref_yaw, nearest)) <= START_HEADING:
                self.direction, self.arc = nearest, None
            elif stopped and mode == "stop":
                self.prepare_merge(state)
            else:
                raise ValueError("Stop before planning a merge onto the track")

        if self.direction is None:
            raise ValueError("Autonomous travel direction has not been selected")
        if self.arc is not None:
            index = self.check_merge_motion(state, perf_counter() if now is None else now)
            if index < self.arc.handoff:
                return self.direction, (self.merge_speed, self.arc.steering)
        if abs(heading_error(state[2], ref_yaw, self.direction)) >= math.pi / 2:
            raise ValueError("Vehicle is facing away from the selected direction")
        return self.direction, None

    def check_merge_motion(self, state, now):
        try:
            if self.merge_failed:
                raise ValueError("Merge aborted; release autonomy and stop")
            if math.hypot(state[3], state[4]) > self.merge_speed + .10:
                raise ValueError("Vehicle exceeded merge speed")
            index = self.arc.match(state[:3])
            if self.active:
                if self.merge_started is None:
                    self.merge_started = self.last_progress = now
                    self.last_match = (0, now)
                previous_index, previous_time = self.last_match
                allowed = .06 + (now - previous_time) * (self.merge_speed + .10)
                if abs(index - previous_index) * ARC_STEP > allowed:
                    raise ValueError("Localization jumped along the merge")
                self.last_match = (index, now)
                if index >= self.furthest_sample + 2:
                    self.furthest_sample, self.last_progress = index, now
                if now - self.last_progress > 1.2 or now - self.merge_started > 8.:
                    raise ValueError("Forward merge timed out")
            return index
        except ValueError:
            self.merge_failed = self.active
            raise

    def prepare_merge(self, state):
        if self.pending is not None:
            if not self.pending.done():
                raise ValueError("Planning a forward merge")
            pending, self.pending = self.pending, None
            try:
                plan = pending.result()
            except Exception as exc:
                raise ValueError("Forward merge planner failed") from exc
            if (np.linalg.norm(state[:2] - self.pose[:2]) <= .025
                    and abs(math.remainder(state[2] - self.pose[2], math.tau)) <= .04):
                if plan is not None:
                    self.direction, self.arc = plan
                return
            self.pose = None
        if self.pose is None and 0. < self.merge_speed <= .30:
            self.pose = state[:3].copy()
            self.pending = self.executor.submit(find_merge, self.track, state,
                                                self.wheelbase, self.steering_limit)
        if self.arc is None:
            self.direction = None
            raise ValueError("Waiting for a feasible forward merge")
