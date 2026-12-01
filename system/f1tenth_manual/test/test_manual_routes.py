import importlib.util
import os
from pathlib import Path
import unittest
from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

launch_path = os.environ.get('MANUAL_TEST_LAUNCH', str(Path(__file__).resolve().parents[1] / 'launch/manual.launch.py'))
spec = importlib.util.spec_from_file_location('manual_launch', launch_path)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

class Routes(unittest.TestCase):
    def routes(self, stage, steering):
        c = LaunchContext()
        c.launch_configurations.update(stage=stage, gamepad='true', gamepad_profile='', config_file='', steering=steering)
        actions = m.nodes(c)
        out = []
        for a in actions:
            if isinstance(a, Node):
                out.append({perform_substitutions(c,k):perform_substitutions(c,v)
                            for k,v in a._Node__remappings})
        return out
    def test_drive_connects_both_actuators_only_when_requested(self):
        routes = self.routes('drive','true')
        driver = next(r for r in routes if 'commands/motor/current' in r)
        converter = next(r for r in routes if 'ackermann_cmd' in r)
        self.assertEqual(driver['commands/servo/position'], converter['commands/servo/position'])
        self.assertEqual(driver['commands/motor/speed'], converter['commands/motor/speed'])
        self.assertEqual(driver['commands/servo/position'], '/manual/servo_position')
        for mode in ('current','brake','duty_cycle','position'):
            self.assertEqual(driver['commands/motor/'+mode],'/manual/disabled/'+mode)
    def test_telemetry_never_connects_actuators(self):
        routes = self.routes('telemetry','true')
        self.assertEqual(len(routes),1)
        self.assertEqual(routes[0]['commands/servo/position'],'/manual/disabled/servo')
        self.assertEqual(routes[0]['commands/motor/speed'],'/manual/disabled/speed')
    def test_default_drive_still_disables_steering(self):
        routes = self.routes('drive','false')
        driver = next(r for r in routes if 'commands/motor/current' in r)
        self.assertEqual(driver['commands/servo/position'],'/manual/disabled/servo')
    def test_dry_run_never_creates_driver(self):
        self.assertFalse(any('commands/motor/current' in r for r in self.routes('dry-run','true')))

if __name__=='__main__': unittest.main(verbosity=2)
