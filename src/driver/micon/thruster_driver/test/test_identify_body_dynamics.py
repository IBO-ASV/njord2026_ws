import csv
import importlib.util
import tempfile
import unittest
from pathlib import Path

import numpy as np

_PATH = Path(__file__).parents[1] / 'scripts' / 'identify_body_dynamics.py'
_SPEC = importlib.util.spec_from_file_location('identify_body_dynamics', _PATH)
_MODULE = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_MODULE)


class IdentificationTest(unittest.TestCase):
    def test_recovers_synthetic_body_response(self):
        dt = 0.02
        a = np.diag([-0.4, -0.5, -0.6])
        b = np.array([[1.0, 0.1, -0.2], [0.2, 0.9, 0.1], [0.1, -0.1, 0.8]])
        bias = np.array([0.01, -0.02, 0.03])
        velocity = np.zeros(3)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'samples.csv'
            with path.open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(_MODULE.COLUMNS)
                for i in range(5000):
                    t = i * dt
                    duty = 0.2 * np.array([np.sin(.7*t), np.sin(1.1*t), np.sin(1.7*t)])
                    writer.writerow([t, *velocity, *duty])
                    velocity = velocity + dt * (a @ velocity + b @ duty + bias)
            result = _MODULE.fit(path, 1, 0, 0.7)
            with self.assertRaisesRegex(ValueError, "separate experiment"):
                _MODULE.fit(path, 1, 0, 0.7, holdout=path)
            holdout = Path(directory) / 'holdout.csv'
            velocity = np.zeros(3)
            with holdout.open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(_MODULE.COLUMNS)
                for i in range(3000):
                    t = i * dt
                    duty = 0.2 * np.array([np.sin(.6*t), np.sin(1.2*t), np.sin(1.9*t)])
                    writer.writerow([t, *velocity, *duty])
                    velocity = velocity + dt * (a @ velocity + b @ duty + bias)
            independent = _MODULE.fit(path, 1, 0, 0.7, holdout=holdout)
            self.assertEqual(independent['validation_kind'], 'independent_file')
            self.assertLess(max(independent['validation_rmse']), 0.01)
        np.testing.assert_allclose(np.array(result['identified_a']).reshape(3, 3), a, atol=0.03)
        np.testing.assert_allclose(np.array(result['identified_b']).reshape(3, 3), b, atol=0.03)
        np.testing.assert_allclose(result['identified_bias'], bias, atol=0.01)
        self.assertLess(max(result['validation_rmse']), 0.01)

    def test_four_thruster_columns(self):
        dt = 0.02
        a = np.diag([-0.4, -0.5, -0.6])
        b = np.array([[1., 0.1, -0.2, .2], [0.2, .9, .1, -.3], [.1, -.1, .8, .4]])
        velocity = np.zeros(3)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'samples.csv'
            with path.open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow((*_MODULE.COLUMNS, 'duty_4'))
                for i in range(6000):
                    t = i * dt
                    duty = 0.2 * np.array([np.sin(.7*t), np.sin(1.1*t), np.sin(1.7*t), np.sin(2.1*t)])
                    writer.writerow([t, *velocity, *duty])
                    velocity = velocity + dt * (a @ velocity + b @ duty)
            result = _MODULE.fit(path, 1, 0, 0.7, 4, 1.0)
        np.testing.assert_allclose(np.array(result['identified_b']).reshape(3, 4), b, atol=0.03)

    def test_rejects_no_excitation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'samples.csv'
            with path.open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(_MODULE.COLUMNS)
                for i in range(200):
                    writer.writerow([i * 0.02, 0, 0, 0, 0, 0, 0])
            with self.assertRaisesRegex(ValueError, 'excitation'):
                _MODULE.fit(path, 5, 0, 0.7)


if __name__ == '__main__':
    unittest.main()
