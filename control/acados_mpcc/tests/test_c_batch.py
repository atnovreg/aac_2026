"""The batched C solver path must reproduce the Python acados calls."""
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

from control.acados_mpcc.controller import Controller, default_config
from control.acados_mpcc.slash_model import load_parameters
from control.acados_mpcc.track import Track
from navigation.localization3d.soft_runtime import SoftController


class CBatchEquivalenceTests(unittest.TestCase):
    def test_indoor_soft_parameters_and_two_steps_match_python(self):
        inputs = Path(__file__).resolve().parents[3] / 'navigation/localization3d/inputs'
        track = Track.from_csv(inputs / 'track.csv').reversed()
        config = dict(default_config(), model='slash_58276_74', model_parameters=load_parameters(),
                      solver='SQP_RTI', hessian='GAUSS_NEWTON', horizon=4, condensing_horizon=4,
                      soft_profile=str(inputs / 'soft_profile.npz'))
        reference = track.reference(track.length - .02)
        state = np.r_[reference['center'], reference['yaw'], 1., 0., 0., track.length - .02]
        previous = np.zeros(3)
        with tempfile.TemporaryDirectory() as directory:
            batched = SoftController(track, dict(config, runtime_backend='c_batch'),
                                     Path(directory) / 'batch', reverse=True)
            python = SoftController(track, config, Path(directory) / 'python', reverse=True)
            with self.assertRaisesRegex(ValueError, 'input dimensions'):
                batched.c_batch.step(np.zeros((5, 10)), np.zeros((4, 3)), np.zeros((5, 4)),
                                     np.zeros(5), np.ones(5))
            for _ in range(2):
                expected, expected_diag = python.solve(state, previous)
                actual, actual_diag = batched.solve(state, previous)
                self.assertEqual(expected_diag['status'], 0)
                self.assertEqual(actual_diag['status'], 0)
                np.testing.assert_allclose(actual, expected, rtol=1e-7, atol=1e-8)
                np.testing.assert_allclose(batched.prediction, python.prediction, rtol=1e-7, atol=1e-8)
                np.testing.assert_allclose(batched.increments, python.increments, rtol=1e-7, atol=1e-8)
                previous = expected

    def test_two_control_steps_match_python_backend(self):
        updates = yaml.safe_load(Path(
            'results/건지광장/jetson_mpcc/20261002_selected_run.yaml').read_text())
        config = default_config()
        config['weights'].update(updates.pop('weights'))
        config.update(updates)
        config['model_parameters'] = load_parameters(config.get('model_parameters'))
        config['horizon'] = 4
        config['condensing_horizon'] = 4
        track = Track.from_csv(Path(config['track']) / 'track.csv')
        reference = track.reference(0.)
        state = np.r_[reference['center'], reference['yaw'], 1., 0., 0., 0.]
        previous_input = np.zeros(3)

        with tempfile.TemporaryDirectory() as directory:
            python_config = dict(config, runtime_backend='python')
            c_config = dict(config, runtime_backend='c_batch')
            python = Controller(track, python_config, Path(directory) / 'python')
            c_batch = Controller(track, c_config, Path(directory) / 'c_batch')
            self.assertIsNotNone(c_batch.c_batch)
            for _ in range(2):
                expected, expected_diag = python.solve(state, previous_input)
                actual, actual_diag = c_batch.solve(state, previous_input)
                self.assertEqual(expected_diag['status'], actual_diag['status'])
                np.testing.assert_allclose(actual, expected, rtol=1e-7, atol=1e-8)
                np.testing.assert_allclose(c_batch.prediction, python.prediction,
                                           rtol=1e-7, atol=1e-8)
                np.testing.assert_allclose(c_batch.increments, python.increments,
                                           rtol=1e-7, atol=1e-8)
                previous_input = expected


if __name__ == '__main__':
    unittest.main()
