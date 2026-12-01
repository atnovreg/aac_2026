"""Run the indoor MINCURV MPCC and optionally publish speed setpoints."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
import csv
import json
import math
from multiprocessing import get_context
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter
from types import SimpleNamespace

import casadi as ca
import numpy as np
import yaml

from navigation.localization3d.soft_runtime import SoftController
from system.f1tenth.drive_selector import DriveSelector
from system.f1tenth.workspace import find_workspace
from .controller import ROLLING_SPEED_MPS, default_config, state_bounds
from .indoor_start import IndoorStart, START_HEADING
from .ros_input import check_time, stamp_ns
from .simulation import assess_pose, input_increment_violation
from .slash_model import load_parameters
from .track import Track


def speed_setpoint(prediction, dt, steering, limit, min_start_speed=0.):
    """Use the next LiDAR cycle, or the first reachable VESC setpoint at launch."""
    times = np.arange(len(prediction)) * dt
    speed = np.interp(.10, times, prediction[:, 3])
    if prediction[0, 3] < min_start_speed and speed < min_start_speed:
        if speed <= prediction[0, 3] or limit < min_start_speed:
            return 0., 0.
        for planned in prediction[(times > .10) & (times <= DriveSelector.COMMAND_TIMEOUT), 3]:
            if planned <= speed:
                return 0., 0.
            speed = planned
            if speed >= min_start_speed:
                break
        else:
            return 0., 0.
    return (float(np.clip(speed, 0., limit)),
            float(np.clip(steering, -DriveSelector.MAX_AUTO_STEER_RAD, DriveSelector.MAX_AUTO_STEER_RAD)))


class ShadowCsv:
    def __init__(self, stream):
        self.writer = csv.writer(stream)
        self.writer.writerow([
            "stamp_ns", "received_ns", "x_m", "y_m", "yaw_rad", "vx_mps",
            "vy_mps", "yaw_rate_rad_s", "s_m", "accepted", "reason",
            "solver_status", "solve_cycle_ms", "drive_normalized",
            "steering_rad", "progress_speed_mps",
        ])

    def write(self, message, now, *, diagnostics=None, control=None, reason=""):
        result = ("", "", "", "", "") if diagnostics is None else (
            diagnostics["status"], 1000 * diagnostics["cycle_time_s"], *control,
        )
        self.writer.writerow([
            stamp_ns(message.header), now, *message.state,
            int(diagnostics is not None), reason, *result,
        ])


class OutsideCorridor(ValueError):
    """A candidate trajectory failed a track boundary check."""


class Shadow:
    """Previous input is internal shadow history, initially zero at each restart."""

    def __init__(self, track_csv, build_dir, speed_limit=0., *, direction=1,
                 runtime_backend="c_batch"):
        track_csv = Path(track_csv)
        if direction not in (1, -1):
            raise ValueError("Track direction must be 1 or -1")
        self.direction = direction
        validation = json.loads(track_csv.with_name("validation.json").read_text())
        if not validation["geometry_valid"] or "vehicle-centre offsets" not in validation.get("boundary_semantics", ""):
            raise ValueError("Expected a validated indoor track with vehicle-centre offset widths")
        config = default_config()
        selected = find_workspace(__file__) / "src/aac_2026/system/f1tenth/config/selected_run.yaml"
        updates = yaml.safe_load(selected.read_text())
        config["weights"].update(updates.pop("weights", {}))
        config.update(updates)
        config.update(model_parameters=load_parameters(), standing_start=True, vehicle_width=0., safety_scaling=1.,
                      soft_profile=str(track_csv.with_name("soft_profile.npz")), runtime_backend=runtime_backend)
        if speed_limit:
            config["speed_max"] = min(config.get("speed_max", 4.), speed_limit + .1)
            config["model_parameters"]["steering_limit"] = min(
                config["model_parameters"]["steering_limit"], DriveSelector.MAX_AUTO_STEER_RAD)
        self.track = Track.from_csv(track_csv)
        if direction == -1:
            self.track = self.track.reversed()
        self.controller = SoftController(self.track, config, build_dir, reverse=direction == -1)
        model = self.controller.ocp.model
        step = ca.Function("launch_step", [model.x, model.u], [model.disc_dyn_expr])
        self.launch_rollout = step.mapaccum(self.controller.n)
        self.lower, self.upper = state_bounds(self.track, config)
        self.tolerance = config["constraint_tolerance"]
        self.stamp = self.clock = self.last_standstill = None
        self.reset()

    def reset(self):
        if self.controller.prediction is not None:
            self.controller.solver.reset()
        self.controller.prediction = self.controller.increments = None
        self.previous = np.zeros(3)
        self.last_state = None

    def seed_merge_handoff(self, stamp, steering, speed):
        self.last_standstill = stamp
        self.previous[1:] = steering, max(speed, 0.)

    def preview_merge(self, message, now, map_frame, arc, speed):
        """Check that MPCC can continue from the planned, moving handoff pose."""
        pose = arc.poses[arc.handoff]
        wheelbase = self.controller.config["model_parameters"]["wheelbase"]
        turn = math.tan(arc.steering)
        beta = math.atan(.5 * turn)
        vx = speed * math.cos(beta)
        progress = self.track.project(pose[:2], self.direction * message.state[6])
        state = [*pose, vx, speed * math.sin(beta), vx * turn / wheelbase, self.direction * progress]
        previous_times = self.stamp, self.clock, self.last_standstill
        self.reset()
        try:
            self.stamp = self.clock = None
            self.seed_merge_handoff(stamp_ns(message.header), arc.steering, vx)
            self.update(SimpleNamespace(header=message.header, state=state), now, map_frame)
        finally:
            self.reset()
            self.stamp, self.clock, self.last_standstill = previous_times

    def update(self, message, now, map_frame):
        try:
            stamp = stamp_ns(message.header)
            if self.clock is not None and now < self.clock:
                self.reset()
                self.stamp = self.last_standstill = None
            self.clock = now
            check_time(stamp, now)
            previous_stamp = self.stamp
            if previous_stamp is not None and stamp <= previous_stamp:
                raise ValueError("Duplicate or out-of-order feedback")
            if previous_stamp is not None and stamp - previous_stamp > 500_000_000:
                self.reset()
            self.stamp = stamp
            if message.header.frame_id != map_frame:
                raise ValueError(f"Expected solver state in {map_frame}")
            state = np.array(message.state, dtype=float)
            if state.shape != (7,) or not np.isfinite(state).all():
                raise ValueError("Expected seven finite states")
            # The OCP bounds progress to a single lap and yaw to a bounded interval.
            state[6] = (self.direction * state[6]) % self.track.length
            state[2] = math.remainder(state[2], math.tau)
            stopped = math.hypot(state[3], state[4]) <= .05
            if stopped:
                # At rest the last requested throttle may never have reached the wheels.
                self.reset()
                state[3] = 0.
            if self.last_state is not None and (
                abs(state[6] - self.last_state[6]) > self.track.length / 2
                or abs(state[2] - self.last_state[2]) > math.pi
            ):
                self.reset()
            if np.any(state < self.lower[:7]) or np.any(state > self.upper[:7]):
                raise ValueError("Measurement outside Slash model state bounds")
            progress, _, violation = assess_pose(self.track, state, state[6], 0.)
            if violation > self.tolerance or abs(progress - state[6]) > .05:
                raise ValueError("Measurement outside the track corridor or inconsistent progress")
            launching = state[3] < ROLLING_SPEED_MPS
            if launching:
                yaw_error = math.remainder(state[2] - self.track.reference(progress)["yaw"], math.tau)
                if abs(yaw_error) > START_HEADING:
                    raise ValueError("Start heading differs from track direction by more than 45 degrees")
            if stopped:
                self.last_standstill = stamp
            horizon = self.controller.n * self.controller.config["dt"]
            starting = self.last_standstill is not None and (stamp - self.last_standstill) * 1e-9 <= horizon
            start = perf_counter()
            shift = True
            if previous_stamp is not None and self.controller.prediction is not None:
                elapsed = stamp - previous_stamp
                # Shift the linearization to the next scan on the 10 Hz LiDAR path.
                if 80_000_000 <= elapsed <= 120_000_000:
                    steps = round(elapsed * 1e-9 / self.controller.config["dt"])
                    self.controller.shift_prediction(min(self.controller.n, max(1, steps)))
                    shift = False
            try:
                control, diagnostics = self._solve_checked(state, starting or launching, shift=shift)
            except OutsideCorridor:
                if not starting:
                    raise
                # One more RTI linearization at the same measurement and previous input.
                control, diagnostics = self._solve_checked(state, True, shift=False)
            diagnostics["cycle_time_s"] = perf_counter() - start
            self.previous = control.copy()
            self.last_state = state
            return diagnostics
        except (RuntimeError, ValueError):
            self.reset()
            raise

    def _solve_checked(self, state, launching, shift):
        control, diagnostics = self.controller.solve(state, self.previous, shift=shift)
        status = diagnostics["status"]
        if status or not np.isfinite(control).all() or not np.isfinite(diagnostics["residuals"]).all():
            raise ValueError(f"acados status={status}, residuals={diagnostics['residuals']}")
        if (np.any(control < self.lower[7:10] - self.tolerance)
                or np.any(control > self.upper[7:10] + self.tolerance)
                or input_increment_violation(control, self.previous, self.controller.config) > self.tolerance):
            raise ValueError("Solver input constraints exceeded")
        prediction = self.controller.prediction[1:]
        progress = prediction[:, 6]
        if launching:
            # Integrate the optimized inputs from the measured pose as well as checking the RTI path.
            scale = self.controller.scale
            initial = np.r_[state, self.previous] / scale
            rollout = np.asarray(self.launch_rollout(initial, self.controller.increments.T)).T * scale
            prediction = np.vstack((prediction, rollout))
        if (not np.isfinite(prediction).all() or np.any(prediction < self.lower - self.tolerance)
                or np.any(prediction > self.upper + self.tolerance)):
            raise ValueError("Prediction outside model state bounds")
        if launching:
            progress = np.r_[progress, self.track.project_near(rollout[:, :2], rollout[:, 6])]
        ref = self.track.reference(progress)
        delta = prediction[:, :2] - ref["center"]
        offset = ref["tangent"][:, 0] * delta[:, 1] - ref["tangent"][:, 1] * delta[:, 0]
        if (np.any(offset < -ref["width_right"] - self.tolerance)
                or np.any(offset > ref["width_left"] + self.tolerance)):
            raise OutsideCorridor("Prediction outside track corridor")
        if launching:
            self.controller.prediction[1:] = rollout
        return control, diagnostics


def main():
    import rclpy
    from aac_msgs.msg import MpccStateStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init()
    node = Node("mpcc_shadow")
    received = accepted = 0
    rejections = Counter()
    try:
        path = node.declare_parameter("track_csv", "").value
        if not path:
            raise ValueError("Set track_csv to the indoor MINCURV track used by mpcc_input")
        frame = node.declare_parameter("map_frame", "indoor_map").value
        log_path = node.declare_parameter("log_csv", "").value
        speed_limit = node.declare_parameter("drive_speed_limit", 0.).value
        min_start_speed = node.declare_parameter("drive_min_start_speed", 0.).value
        auto_direction = node.declare_parameter("auto_direction", False).value
        runtime_backend = node.declare_parameter("runtime_backend", "c_batch").value
        if not 0. <= min_start_speed <= speed_limit:
            raise ValueError("drive_min_start_speed must be between 0 and drive_speed_limit")
        publisher = None
        if speed_limit != 0.:
            if not math.isfinite(speed_limit) or speed_limit < 0.:
                raise ValueError("drive_speed_limit must be finite and nonnegative")
            from ackermann_msgs.msg import AckermannDriveStamped
            publisher = node.create_publisher(AckermannDriveStamped, "/mpcc/drive_request", 1)

        def publish_request(header, speed=0., steering=0.):
            if publisher is not None:
                message = AckermannDriveStamped()
                message.header.stamp = header.stamp
                message.header.frame_id = "base_link"
                message.drive.speed = speed
                message.drive.steering_angle = steering
                publisher.publish(message)

        with ExitStack() as resources:
            results = ShadowCsv(resources.enter_context(open(log_path, "x", newline="", buffering=1))) if log_path else None
            directory = Path(resources.enter_context(TemporaryDirectory(prefix="aac-mpcc-shadow-")))
            fixed_solver = Shadow(path, directory / "original", speed_limit, runtime_backend=runtime_backend)
            solvers = {1: fixed_solver}
            start = None
            mode, mode_received = "", -math.inf
            previous_solver = None
            merging = False
            checked_arc = None
            if auto_direction:
                if publisher is None:
                    raise ValueError("Automatic track direction requires a drive speed limit")
                solvers[-1] = Shadow(path, directory / "opposite", speed_limit, direction=-1,
                                     runtime_backend=runtime_backend)
                worker = resources.enter_context(ProcessPoolExecutor(max_workers=1, mp_context=get_context("spawn")))
                vehicle = fixed_solver.controller.config["model_parameters"]
                start = IndoorStart(fixed_solver.track, worker, vehicle["wheelbase"], vehicle["steering_limit"],
                                    max(min(.25, speed_limit), min_start_speed))

                def receive_mode(message):
                    nonlocal mode, mode_received
                    mode, mode_received = message.data, perf_counter()

                node.create_subscription(String, "/drive/mode", receive_mode, 1)

            def receive(message):
                nonlocal received, accepted, previous_solver, merging, checked_arc
                received += 1
                now = node.get_clock().now().nanoseconds
                try:
                    solver = fixed_solver
                    if start is not None:
                        stamp = stamp_ns(message.header)
                        if (message.header.frame_id != frame or len(message.state) != 7
                                or not all(map(math.isfinite, message.state))):
                            raise ValueError("Invalid feedback for direction selection")
                        start.accept_feedback(stamp, now)
                        if (mode not in ("stop", "manual", "auto")
                                or perf_counter() - mode_received > DriveSelector.COMMAND_TIMEOUT):
                            raise ValueError("Waiting for current drive selector mode")
                        direction, merge_command = start.update(np.asarray(message.state), mode)
                        solver = solvers[direction]
                        if merge_command is not None:
                            if start.arc is not checked_arc:
                                try:
                                    solver.preview_merge(message, now, frame, start.arc, start.merge_speed)
                                except (RuntimeError, ValueError) as exc:
                                    start.direction = start.arc = None
                                    raise ValueError(f"Cannot hand merge off to MPCC: {exc}") from exc
                                checked_arc = start.arc
                            if (node.get_clock().now().nanoseconds - stamp) * 1e-9 > DriveSelector.COMMAND_TIMEOUT:
                                raise ValueError("Merge feedback is too old for a drive command")
                            if previous_solver is not None:
                                previous_solver.reset()
                                previous_solver = None
                            merging = True
                            publish_request(message.header, *merge_command)
                            if results is not None:
                                results.write(message, now, reason="forward merge")
                            node.get_logger().info("Following a low-speed forward merge",
                                                   throttle_duration_sec=2.)
                            return
                        if solver is not previous_solver:
                            solver.reset()
                            solver.last_standstill = None
                            if merging and start.arc is not None:
                                solver.seed_merge_handoff(stamp, start.arc.steering, message.state[3])
                            previous_solver = solver
                            label = "recorded order" if direction == 1 else "opposite order"
                            node.get_logger().info(f"MPCC tracking in {label}")
                    stats = solver.update(message, now, frame)
                    check_time(stamp_ns(message.header), node.get_clock().now().nanoseconds)
                    if merging:
                        start.arc = None
                        merging = False
                except (RuntimeError, ValueError) as exc:
                    if previous_solver is not None:
                        previous_solver.reset()
                    elif start is None:
                        fixed_solver.reset()
                    if merging and start.arc is not None:
                        start.merge_failed = True
                    merging = False
                    publish_request(message.header)
                    rejections[str(exc).split(", residuals=")[0]] += 1
                    if results is not None:
                        results.write(message, now, reason=str(exc))
                    node.get_logger().warning(str(exc), throttle_duration_sec=2.)
                    return
                accepted += 1
                if publisher is not None:
                    publish_request(message.header, *speed_setpoint(
                        solver.controller.prediction, solver.controller.config["dt"],
                        solver.previous[1], speed_limit, min_start_speed))
                if results is not None:
                    results.write(message, now, diagnostics=stats, control=solver.previous)
                node.get_logger().info(f"stamp_ns={solver.stamp} acados status={stats['status']} "
                                       f"cycle_ms={1000 * stats['cycle_time_s']:.1f}")

            node.create_subscription(MpccStateStamped, "/mpcc/state", receive, 1)
            node.get_logger().info(f"Shadow solver ready for /mpcc/state on {path}")
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print("Shadow summary " + json.dumps(dict(received=received, accepted=accepted,
                                                rejected_by_reason=dict(rejections))), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
