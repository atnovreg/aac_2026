"""Connect PS5, MPCC, and VESC with a single owner of final commands."""
from math import isfinite
import os
from pathlib import Path
import socket
import time

import yaml

from .drive_selector import DriveSelector, HardwareLimits, OperatorInput


DRIVE_PERIOD_S = .02
MAP_REFERENCE_WAIT_S = 2 * DRIVE_PERIOD_S


def vesc_feedback_notifier(sock, address):
    if address.startswith('@'):
        address = '\0' + address[1:]
    next_send = 0.
    ready = False

    def refresh():
        nonlocal next_send, ready
        now = time.monotonic()
        if now < next_send:
            return
        next_send = now + 1.
        try:
            sock.sendto(b'WATCHDOG=1' if ready else b'READY=1\nWATCHDOG=1', address)
        except OSError:
            return
        ready = True

    return refresh


def load_config(calibration_path, manual_path):
    config = yaml.safe_load(Path(calibration_path).read_text())
    manual = yaml.safe_load(Path(manual_path).read_text())
    mapping = manual['/vesc/ackermann_to_vesc']['ros__parameters']
    driver = manual['/vesc/vesc_driver']['ros__parameters']
    config.update(
        manual_erpm_gain=mapping['speed_to_erpm_gain'],
        manual_erpm_offset=mapping['speed_to_erpm_offset'],
        manual_erpm_limit=min(-driver['speed_min'], driver['speed_max']),
        manual_servo_gain=mapping['steering_angle_to_servo_gain'],
        manual_servo_center=mapping['steering_angle_to_servo_offset'],
        servo_min=driver['servo_min'], servo_max=driver['servo_max'],
    )
    control = manual['/manual_control']['ros__parameters']
    buttons = [control[name] for name in ('arm_button', 'stop_button', 'deadman_button')]
    buttons.append(config['auto_button'])
    if len(set(buttons)) != len(buttons) or any(type(index) is not int or index < 0 for index in buttons):
        raise ValueError('PS5 drive buttons must be distinct nonnegative indices')
    return HardwareLimits(config), buttons


def main():
    from ackermann_msgs.msg import AckermannDriveStamped
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import Joy, TimeReference
    from std_msgs.msg import Float64, String
    from vesc_msgs.msg import VescStateStamped

    rclpy.init()
    node = rclpy.create_node('aac_drive_selector')
    notify_socket = None
    try:
        limits, buttons = load_config(
            node.declare_parameter('calibration_file', '').value,
            node.declare_parameter('manual_config', '').value,
        )
        hardware = node.declare_parameter('hardware', False).value
        notify_feedback = None
        if hardware and (address := os.environ.get('NOTIFY_SOCKET')):
            notify_socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK)
            notify_feedback = vesc_feedback_notifier(notify_socket, address)
        topics = '/vesc/commands' if hardware else '/drive/preview'
        motor = node.create_publisher(Float64, f'{topics}/motor/speed', 1)
        servo = node.create_publisher(Float64, f'{topics}/servo/position', 1)
        mode = node.create_publisher(String, '/drive/mode', 1)
        fusion = node.declare_parameter('odometry_fusion', False).value
        applied = node.create_publisher(AckermannDriveStamped, '/drive/applied', 10) if fusion else None
        map_pose_topic = node.resolve_topic_name(node.declare_parameter('map_pose_topic', '/localization/odom').value)
        if fusion:
            from navigation.localization3d.odom_fusion import MAX_MAP_AGE_NS
            anchor_history_ns = round(limits.auto_command_hold_s * 1e9)
        anchors = {}
        auto_request_stamp = 0
        missing_map_since = None
        selector = DriveSelector(limits)
        previous_mode = None
        previous_armed = False

        def source_time(header, timeout):
            stamp = header.stamp.sec*1_000_000_000 + header.stamp.nanosec
            age = node.get_clock().now().nanoseconds - stamp
            if stamp > 0 and -50_000_000 <= age <= int(timeout*1e9):
                return time.monotonic() - max(0., age/1e9)
            return None

        def joy(msg):
            controls = None
            stamp = source_time(msg.header, selector.JOY_TIMEOUT)
            if len(msg.buttons) > max(buttons) and stamp is not None:
                controls = OperatorInput(*(bool(msg.buttons[index]) for index in buttons))
            received = time.monotonic()
            selector.operator(controls, stamp if stamp is not None else received, received_at=received)

        def wheel(msg):
            stamp = source_time(msg.header, selector.FEEDBACK_TIMEOUT)
            if stamp is not None:
                state = msg.state
                selector.feedback(state.speed, state.controller_id, state.fault_code, stamp)
                if notify_feedback is not None and state.controller_id == limits.controller_id and isfinite(state.speed):
                    notify_feedback()

        def command(msg, receiver):
            stamp = source_time(msg.header, selector.COMMAND_TIMEOUT)
            if msg.header.frame_id == 'base_link' and stamp is not None:
                receiver(msg.drive.speed, msg.drive.steering_angle, stamp)
            else:
                receiver(float('nan'), 0., time.monotonic())

        def auto_command(msg):
            nonlocal auto_request_stamp
            auto_request_stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            command(msg, selector.autonomy)

        def map_reference(msg):
            stamp = msg.time_ref.sec * 1_000_000_000 + msg.time_ref.nanosec
            prediction = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            now = node.get_clock().now().nanoseconds
            if (msg.header.frame_id == 'indoor_map' and msg.source == map_pose_topic
                    and 0 < stamp <= prediction <= now and now - prediction <= anchor_history_ns):
                # Keep the source stamp long enough to recognize an expired map on a held command.
                for key in tuple(anchors):
                    if not 0 <= now - key <= anchor_history_ns:
                        del anchors[key]
                anchors[prediction] = stamp

        def publish():
            nonlocal previous_mode, previous_armed, missing_map_since
            now = time.monotonic()
            stamp = node.get_clock().now()
            map_stamp = anchors.get(auto_request_stamp, 0)
            if fusion and selector.auto_command is not None and not map_stamp:
                # The command and its map reference can arrive on different timer ticks.
                if missing_map_since is None:
                    missing_map_since = now
                invalid_map = now - missing_map_since >= MAP_REFERENCE_WAIT_S
            else:
                missing_map_since = None
                invalid_map = map_stamp > stamp.nanoseconds
            if invalid_map:
                selector.autonomy(0., 0., now)
            map_ready = (not fusion or
                         0 < map_stamp <= stamp.nanoseconds <= map_stamp + MAX_MAP_AGE_NS)
            output = selector.output(now, auto_map_ready=map_ready)
            motor.publish(Float64(data=output.erpm))
            servo.publish(Float64(data=output.servo))
            mode.publish(String(data=output.mode))
            if applied is not None:
                msg = AckermannDriveStamped()
                msg.header.stamp = stamp.to_msg()
                msg.header.frame_id = 'base_link'
                msg.drive.speed = output.erpm / limits.wheel_erpm_per_mps
                msg.drive.steering_angle = (output.servo - limits.auto_servo_center) / limits.auto_servo_gain
                applied.publish(msg)
            if output.mode != previous_mode:
                node.get_logger().info(f'Drive mode {output.mode}')
                previous_mode = output.mode
            if selector.armed != previous_armed:
                node.get_logger().info(f'Drive selector armed={selector.armed}')
                previous_armed = selector.armed
            if (output.mode == 'stop' and selector.joy is not None
                    and selector.joy[1].manual):
                if not selector.fresh(selector.wheel, now, selector.FEEDBACK_TIMEOUT):
                    reason = 'no fresh fault-free VESC feedback from the configured controller'
                elif not selector.fresh(selector.joy, now, selector.JOY_TIMEOUT):
                    reason = 'stale joystick input'
                elif not selector.armed:
                    reason = 'waiting for neutral buttons and a new arm press'
                else:
                    reason = 'no fresh manual command'
                node.get_logger().warning(f'Manual output stopped: {reason}', throttle_duration_sec=2.)

        # Retain reliable input samples during bursts. Source stamps still gate freshness.
        node.create_subscription(Joy, '/manual/joy', joy, 10)
        node.create_subscription(VescStateStamped, '/vesc/sensors/core', wheel, 10)
        node.create_subscription(AckermannDriveStamped, '/manual/ackermann_drive',
                                 lambda msg: command(msg, selector.manual), 10)
        node.create_subscription(AckermannDriveStamped, '/mpcc/drive_request', auto_command, 1)
        if fusion:
            node.create_subscription(TimeReference, '/localization/fused_map_stamp', map_reference, 5)
        node.create_timer(DRIVE_PERIOD_S, publish, clock=Clock(clock_type=ClockType.STEADY_TIME))
        node.get_logger().info(f'Drive selector ready, output namespace {topics}')
        try:
            rclpy.spin(node)
        finally:
            if rclpy.ok():
                motor.publish(Float64(data=0.))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if notify_socket is not None:
            notify_socket.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
