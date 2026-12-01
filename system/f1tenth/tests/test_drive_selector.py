import unittest

from system.f1tenth.drive_selector import DriveSelector, HardwareLimits, OperatorInput


class DriveSelectorTest(unittest.TestCase):
    def setUp(self):
        self.gate = DriveSelector(HardwareLimits(hardware_config()))

    def feed(self, t, operator=OperatorInput(), speed=1.0, manual=(1.0, .1)):
        self.gate.operator(operator, t)
        self.gate.feedback(-3800.0, 117, 0, t)
        self.gate.manual(*manual, t)
        self.gate.autonomy(speed, .1, t)

    def arm(self):
        self.feed(1.0)
        self.feed(1.05, OperatorInput(arm=True))
        self.feed(1.1)

    def test_held_inputs_at_start_cannot_arm(self):
        self.feed(1.0, OperatorInput(arm=True, auto=True))
        self.assertEqual(self.gate.output(1.0).erpm, 0.)

    def test_start_speed_uses_the_installed_controllers_erpm_deadband(self):
        config = hardware_config()
        self.assertEqual(HardwareLimits(config).min_start_speed, 0.)
        config['speed_pid_min_erpm'] = 900.
        self.assertAlmostEqual(HardwareLimits(config).min_start_speed, 900. / 3800.)
        config['speed_pid_min_erpm'] = 12000.
        with self.assertRaises(ValueError):
            HardwareLimits(config)

    def test_manual_override_is_prioritized_and_auto_requires_new_request(self):
        self.arm()
        self.feed(1.15, OperatorInput(auto=True))
        out = self.gate.output(1.15)
        self.assertEqual(out.mode, 'auto')
        self.assertEqual(out.erpm, -3800.)
        self.assertAlmostEqual(out.servo, .35)
        self.feed(1.20, OperatorInput(manual=True, auto=True))
        out = self.gate.output(1.20)
        self.assertEqual(out.mode, 'manual')
        self.assertEqual(out.erpm, -4614.)
        self.assertAlmostEqual(out.servo, .56)
        self.feed(1.25, OperatorInput(auto=True))
        self.assertEqual(self.gate.output(1.25).erpm, 0.)

    def test_bad_or_stale_auto_output_stops_and_requires_release(self):
        self.arm()
        self.feed(1.15, OperatorInput(auto=True))
        self.assertEqual(self.gate.output(1.15).mode, 'auto')
        self.gate.autonomy(0., 0., 1.16)
        self.assertEqual(self.gate.output(1.16).erpm, 0.)
        self.feed(1.17, OperatorInput(auto=True))
        self.assertEqual(self.gate.output(1.17).erpm, 0.)
        self.feed(1.18)
        self.feed(1.19, OperatorInput(auto=True))
        self.assertEqual(self.gate.output(1.19).mode, 'auto')
        for t in [1.29, 1.39, 1.49]:
            self.gate.operator(OperatorInput(auto=True), t)
            self.gate.feedback(-3800., 117, 0, t)
        self.assertEqual(self.gate.output(1.49).erpm, 0.)

    def test_expired_map_pauses_until_a_fresh_request_with_l1_held(self):
        self.arm()
        auto = OperatorInput(auto=True)
        self.feed(1.15, auto)
        self.assertEqual(self.gate.output(1.15).mode, 'auto')
        self.assertEqual(self.gate.output(1.17, auto_map_ready=False).erpm, 0.)
        self.feed(1.19, auto)
        self.assertEqual(self.gate.output(1.19, auto_map_ready=False).erpm, 0.)
        self.feed(1.21, auto)
        self.assertEqual(self.gate.output(1.21).mode, 'auto')

    def test_hard_stops_still_require_operator_action_during_map_pause(self):
        auto = OperatorInput(auto=True)
        for reason in ('stop_button', 'joy_timeout', 'vesc_fault', 'command_timeout'):
            with self.subTest(reason=reason):
                self.gate = DriveSelector(HardwareLimits(hardware_config()))
                self.arm()
                self.feed(1.15, auto)
                self.assertEqual(self.gate.output(1.15).mode, 'auto')
                self.assertEqual(self.gate.output(1.17, auto_map_ready=False).erpm, 0.)
                now = 1.19
                if reason == 'stop_button':
                    self.gate.operator(OperatorInput(auto=True, stop=True), 1.18)
                elif reason == 'vesc_fault':
                    self.gate.feedback(0., 117, 1, 1.18)
                elif reason == 'joy_timeout':
                    now = 1.60
                    self.gate.feedback(0., 117, 0, now)
                    self.gate.autonomy(1., .1, now)
                elif reason == 'command_timeout':
                    now = 1.42
                    self.gate.operator(auto, now)
                    self.gate.feedback(0., 117, 0, now)
                self.assertEqual(self.gate.output(now, auto_map_ready=False).mode, 'stop')
                self.feed(now + .02, auto)
                self.assertEqual(self.gate.output(now + .02).mode, 'stop')

    def test_extended_auto_hold_expires_and_requires_l1_release(self):
        config = dict(hardware_config(), auto_command_hold_s=.30)
        self.gate = DriveSelector(HardwareLimits(config))
        self.arm()
        auto = OperatorInput(auto=True)
        self.feed(1.15, auto)
        self.assertEqual(self.gate.output(1.15).mode, 'auto')
        self.gate.operator(auto, 1.41)
        self.gate.feedback(-1000., 117, 0, 1.41)
        self.assertEqual(self.gate.output(1.41).mode, 'auto')
        self.assertEqual(self.gate.output(1.451).mode, 'stop')
        self.feed(1.46, auto)
        self.assertEqual(self.gate.output(1.46).mode, 'stop')
        self.feed(1.47)
        self.feed(1.48, auto)
        self.assertEqual(self.gate.output(1.48).mode, 'auto')

    def test_extended_hold_only_applies_to_the_selected_command(self):
        auto = OperatorInput(auto=True)
        for case in ('new_request', 'release_repress', 'manual'):
            with self.subTest(case=case):
                config = dict(hardware_config(), auto_command_hold_s=.30)
                self.gate = DriveSelector(HardwareLimits(config))
                self.arm()
                self.feed(1.15, auto)
                self.assertEqual(self.gate.output(1.15).mode, 'auto')
                if case == 'new_request':
                    self.gate.autonomy(.4, .1, 1.151)
                elif case == 'release_repress':
                    self.gate.operator(OperatorInput(), 1.40)
                operator = OperatorInput(manual=True) if case == 'manual' else auto
                self.gate.operator(operator, 1.41)
                self.gate.feedback(-1000., 117, 0, 1.41)
                self.assertEqual(self.gate.output(1.41).mode, 'stop')

    def test_auto_hold_profile_bounds(self):
        self.assertEqual(HardwareLimits(hardware_config()).auto_command_hold_s, .25)
        for value in (.24, .301, float('nan'), True, '.30'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                HardwareLimits(dict(hardware_config(), auto_command_hold_s=value))

    def test_profile_without_separate_auto_cap_uses_driver_limit(self):
        config = hardware_config()
        del config['auto_speed_mps']
        del config['auto_erpm_limit']
        config['manual_output_erpm_limit'] = 8300.
        self.gate = DriveSelector(HardwareLimits(config))
        self.arm()
        self.feed(1.15, OperatorInput(auto=True), speed=2.5)
        self.assertEqual(self.gate.output(1.15).erpm, -9500.)
        self.gate.feedback(-10001., 117, 0, 1.16)
        self.assertEqual(self.gate.output(1.16).mode, 'stop')
        self.feed(1.20, OperatorInput(manual=True), manual=(3., .1))
        self.assertEqual(self.gate.output(1.20).erpm, -8300.)

    def test_motor_caps_faults_and_operator_stop(self):
        self.arm()
        self.feed(1.15, OperatorInput(auto=True), speed=3.)
        self.assertEqual(self.gate.output(1.15).erpm, 0.)
        self.feed(1.20)
        self.feed(1.25, OperatorInput(auto=True), speed=2.2)
        self.assertEqual(self.gate.output(1.25).erpm, -8300.)
        self.gate.feedback(-8600., 117, 0, 1.26)
        self.assertEqual(self.gate.output(1.26).erpm, 0.)
        self.feed(1.27, OperatorInput(manual=True))
        self.gate.feedback(-1000., 117, 1, 1.27)
        self.assertEqual(self.gate.output(1.27).erpm, 0.)
        self.feed(1.28, OperatorInput(stop=True, manual=True, auto=True))
        self.assertEqual(self.gate.output(1.28).erpm, 0.)


def hardware_config():
    return {
        'wheel_erpm_per_mps': -3800., 'auto_speed_mps': 2.2, 'auto_erpm_limit': 8300.,
        'auto_servo_gain': -1., 'auto_servo_center': .45, 'controller_id': 117,
        'manual_erpm_gain': -4614., 'manual_erpm_offset': 0., 'manual_erpm_limit': 10000.,
        'manual_servo_gain': 1., 'manual_servo_center': .46, 'servo_min': .2, 'servo_max': .8,
    }
