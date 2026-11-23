"""Planar EKF driven by wheel motion, gyroscope, and delayed scan-to-map poses."""
from collections import deque
from dataclasses import dataclass
from math import atan2, cos, sin, tan

import numpy as np


MAX_MAP_AGE_NS = 250_000_000
HISTORY_NS = 600_000_000
MAP_NOISE = np.diag([.06, .06, .05]) ** 2
MOTION_NOISE = np.diag([.10, .10, .14]) ** 2


def wrap(angle):
    return atan2(sin(angle), cos(angle))


@dataclass(frozen=True)
class Motion:
    start: int
    end: int
    speed: float
    yaw_rate: float
    lateral: float

    def project(self, pose, start, end):
        dt = (end - start) * 1e-9
        turn = self.yaw_rate * dt
        heading = pose[2] + turn / 2
        scale = dt * np.sinc(turn / (2 * np.pi))
        dx = scale * (self.speed * cos(heading) - self.lateral * sin(heading))
        dy = scale * (self.speed * sin(heading) + self.lateral * cos(heading))
        projected = pose + [dx, dy, turn]
        projected[2] = wrap(projected[2])
        jac = np.array([[1., 0., -dy], [0., 1., dx], [0., 0., 1.]])
        return projected, jac, dt

    def predict(self, pose, covariance, start, end):
        pose, jac, dt = self.project(pose, start, end)
        return pose, jac @ covariance @ jac.T + MOTION_NOISE * dt


class OdometryFusion:
    def __init__(self, stamp, pose, speed, wheelbase):
        self.stamp = self.map_stamp = self.anchor_stamp = stamp
        self.vehicle_pose = np.asarray(pose, dtype=float).copy()
        self.pose = self.anchor_pose = self.vehicle_pose.copy()
        self.covariance = self.anchor_covariance = MAP_NOISE.copy()
        self.speed, self.wheelbase = speed, wheelbase
        self.yaw_rate = 0.
        self.history = deque()

    @property
    def map_is_fresh(self):
        return 0 <= self.stamp - self.map_stamp <= MAX_MAP_AGE_NS

    def advance(self, stamp, steering, target_speed, measured_speed, *, gyro_yaw_rate=None):
        dt = (stamp - self.stamp) * 1e-9
        if dt <= 0.:
            raise ValueError('Vehicle odometry timestamps must increase')
        previous_speed = self.speed
        change = np.clip((target_speed - previous_speed) / .18, -3., 2.)
        self.speed = float(previous_speed + change * min(dt, .18) if measured_speed is None else measured_speed)
        speed = (previous_speed + self.speed) / 2
        if gyro_yaw_rate is None:
            curvature = tan(steering) / self.wheelbase
            yaw_rate = speed * curvature
            self.yaw_rate = self.speed * curvature
        else:
            yaw_rate = self.yaw_rate = gyro_yaw_rate
        motion = Motion(self.stamp, stamp, speed, yaw_rate, yaw_rate * self.wheelbase / 2)
        self.vehicle_pose, _, _ = motion.project(self.vehicle_pose, motion.start, stamp)
        self.pose, self.covariance = motion.predict(self.pose, self.covariance, motion.start, stamp)
        self.stamp = stamp
        self.history.append(motion)
        while self.history[0].end < stamp - HISTORY_NS:
            self.move_anchor(self.history[0].end)

    def move_anchor(self, stamp):
        self.anchor_pose, self.anchor_covariance = self.replay_until(stamp)
        self.anchor_stamp = stamp
        while self.history and self.history[0].end <= stamp:
            self.history.popleft()

    def replay_until(self, stamp):
        pose, covariance = self.anchor_pose, self.anchor_covariance
        for motion in self.history:
            start, end = max(self.anchor_stamp, motion.start), min(stamp, motion.end)
            if end <= start:
                break
            pose, covariance = motion.predict(pose, covariance, start, end)
        return pose, covariance

    def correct(self, stamp, measured_pose):
        if not max(self.map_stamp + 1, self.anchor_stamp) <= stamp <= self.stamp:
            return False
        pose, covariance = self.replay_until(stamp)
        residual = np.asarray(measured_pose, dtype=float) - pose
        residual[2] = wrap(residual[2])
        innovation = covariance + MAP_NOISE
        # Reject incompatible corrections before replaying newer vehicle motion.
        if residual @ np.linalg.solve(innovation, residual) > 16.27:
            return False
        self.move_anchor(stamp)
        gain = np.linalg.solve(innovation, covariance).T
        self.anchor_pose = pose + gain @ residual
        self.anchor_pose[2] = wrap(self.anchor_pose[2])
        remaining = np.eye(3) - gain
        self.anchor_covariance = remaining @ covariance @ remaining.T + gain @ MAP_NOISE @ gain.T
        self.pose, self.covariance = self.replay_until(self.stamp)
        self.map_stamp = stamp
        return True
