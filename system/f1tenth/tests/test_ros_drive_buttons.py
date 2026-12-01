import tempfile
import unittest
from importlib.util import find_spec
from pathlib import Path
from unittest.mock import Mock, call, patch

import yaml

from system.f1tenth import ros_drive_selector
from system.f1tenth.drive_selector import DriveSelector, OperatorInput
from system.f1tenth.ros_drive_selector import load_config


class VescFeedbackNotifierTest(unittest.TestCase):
    def test_ready_is_followed_by_rate_limited_heartbeats(self):
        sock = Mock()
        refresh = ros_drive_selector.vesc_feedback_notifier(sock, '@vehicle-notify')
        with patch.object(ros_drive_selector, 'time') as clock:
            clock.monotonic.side_effect = (100., 100.5, 101.)
            refresh()
            refresh()
            refresh()

        self.assertEqual(sock.sendto.call_args_list, [
            call(b'READY=1\nWATCHDOG=1', '\0vehicle-notify'),
            call(b'WATCHDOG=1', '\0vehicle-notify'),
        ])


class DriveButtonsTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.manual = Path(directory.name) / 'manual.yaml'
        self.manual.write_text(yaml.safe_dump({
            '/manual_control': {'ros__parameters': {
                'arm_button': 2, 'stop_button': 1, 'deadman_button': 5}},
            '/vesc/ackermann_to_vesc': {'ros__parameters': {
                'speed_to_erpm_gain': -4614., 'speed_to_erpm_offset': 0.,
                'steering_angle_to_servo_gain': 1., 'steering_angle_to_servo_offset': .46}},
            '/vesc/vesc_driver': {'ros__parameters': {
                'speed_min': -10000., 'speed_max': 10000., 'servo_min': .2, 'servo_max': .8}},
        }))
        self.shipped = Path(__file__).resolve().parents[1] / 'config/agx/indoor_drive.yaml'

    def test_indoor_profile_uses_arm_stop_manual_and_auto_buttons(self):
        _, buttons = load_config(self.shipped, self.manual)
        self.assertEqual(buttons, [2, 1, 5, 4])

    def test_indoor_manual_uses_driver_speed_and_clamps_both_servo_endpoints(self):
        car = self.shipped.parents[3] / 'f1tenth_manual/config/manual.car.yaml'
        limits, _ = load_config(self.shipped, car)
        manual = yaml.safe_load(car.read_text())['/manual_control']['ros__parameters']
        self.assertEqual(limits.manual_output_erpm_limit, 10000.)
        self.assertEqual(DriveSelector.MAX_AUTO_STEER_RAD, .30)
        selector = DriveSelector(limits)
        selector.operator(OperatorInput(), 1.)
        selector.operator(OperatorInput(arm=True), 1.01)
        selector.operator(OperatorInput(manual=True), 1.02)
        selector.feedback(0., limits.controller_id, 0, 1.02)
        for sign, servo in ((-1, .2), (1, .8)):
            selector.manual(manual['maximum_speed'], sign * manual['maximum_steering_angle'], 1.03)
            output = selector.output(1.04)
            self.assertEqual(output.mode, 'manual')
            self.assertAlmostEqual(output.erpm, -10000.)
            self.assertAlmostEqual(output.servo, servo)

    def test_auto_cannot_reuse_the_manual_button(self):
        profile = yaml.safe_load(self.shipped.read_text())
        profile['auto_button'] = 5
        path = self.manual.with_name('conflict.yaml')
        path.write_text(yaml.safe_dump(profile))
        with self.assertRaisesRegex(ValueError, 'distinct'):
            load_config(path, self.manual)

    @unittest.skipUnless(find_spec('vesc_msgs') and find_spec('rclpy'), 'requires ROS and VESC messages')
    def test_watchdog_requires_fresh_feedback_from_the_configured_controller(self):
        from vesc_msgs.msg import VescStateStamped

        refresh = Mock()

        def exercise(node):
            wheel = next(sub.callback for sub in node.subscriptions if sub.topic_name == '/vesc/sensors/core')
            telemetry = VescStateStamped()
            telemetry.header.stamp = node.get_clock().now().to_msg()
            telemetry.state.controller_id = 0
            wheel(telemetry)
            refresh.assert_not_called()

            telemetry.header.stamp.sec -= 1
            telemetry.state.controller_id = 117
            wheel(telemetry)
            refresh.assert_not_called()

            telemetry.header.stamp = node.get_clock().now().to_msg()
            wheel(telemetry)
            refresh.assert_called_once_with()

        args = ['selector', '--ros-args', '-p', 'hardware:=true',
                '-p', f'manual_config:={self.manual}', '-p', f'calibration_file:={self.shipped}']
        with patch.dict('os.environ', {'NOTIFY_SOCKET': '@vehicle-notify'}), patch('sys.argv', args), \
                patch('rclpy.spin', exercise), patch('rclpy.publisher.Publisher.publish'), \
                patch.object(ros_drive_selector, 'vesc_feedback_notifier', return_value=refresh):
            ros_drive_selector.main()

    @unittest.skipUnless(find_spec('vesc_msgs') and find_spec('rclpy'), 'requires ROS and VESC messages')
    def test_fused_drive_requires_selected_source_and_fresh_map(self):
        from ackermann_msgs.msg import AckermannDriveStamped
        from rclpy.time import Time
        from sensor_msgs.msg import Joy, TimeReference
        from vesc_msgs.msg import VescStateStamped
        from system.f1tenth.ros_drive_selector import main

        modes = []

        def capture(publisher, message):
            if publisher.topic_name == '/drive/mode':
                modes.append(message.data)

        for selected in ('/localization/odom', '/ndt/map_odom'):
            def exercise(node):
                # Invoke the ROS callbacks directly, with every publisher intercepted.
                callbacks = {sub.topic_name: sub.callback for sub in node.subscriptions}
                tick, = node.timers
                other = '/ndt/map_odom' if selected == '/localization/odom' else '/localization/odom'
                for source, age_ms, expected in ((other, 50, 'stop'), (selected, 300, 'stop'),
                                                  (selected, 50, 'auto')):
                    stamp = node.get_clock().now()
                    wheel = VescStateStamped()
                    wheel.header.stamp = stamp.to_msg()
                    wheel.state.controller_id = 117
                    callbacks['/vesc/sensors/core'](wheel)
                    for button in (None, 2, None, 4):
                        joy = Joy()
                        joy.header.stamp = stamp.to_msg()
                        joy.buttons = [int(i == button) for i in range(6)]
                        callbacks['/manual/joy'](joy)
                    cmd = AckermannDriveStamped()
                    cmd.header.stamp = stamp.to_msg()
                    cmd.header.frame_id = 'base_link'
                    cmd.drive.speed = 1.
                    callbacks['/mpcc/drive_request'](cmd)
                    ref = TimeReference()
                    ref.header.stamp = stamp.to_msg()
                    ref.header.frame_id = 'indoor_map'
                    ref.time_ref = Time(nanoseconds=stamp.nanoseconds - age_ms * 10**6).to_msg()
                    ref.source = source
                    callbacks['/localization/fused_map_stamp'](ref)
                    tick.callback()
                    self.assertEqual(modes[-1], expected, (selected, source, age_ms))

            args = ['selector', '--ros-args', '-p', 'odometry_fusion:=true',
                    '-p', f'manual_config:={self.manual}', '-p', f'calibration_file:={self.shipped}']
            if selected != '/localization/odom':
                args.extend(['-p', f'map_pose_topic:={selected}'])
            with patch('sys.argv', args), patch('rclpy.spin', exercise), \
                    patch('rclpy.publisher.Publisher.publish', capture):
                main()
