"""Reproduce the Siota command-to-body-velocity model without ROS or actuator output."""
import csv
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent
# Input order RR RL FR FL. Reversals are already included. Lever arm = 0.1803 + 0.25 m.
MIX = np.array([[1, 1, 1, 1], [-1, 1, 1, -1],
                [.4303, -.4303, .4303, -.4303]]) / np.sqrt(2)
STEP = 10  # 0.5 s at 20 Hz


def samples(v, u):
    end = (len(v) - 1) // STEP * STEP
    if end < STEP or not np.isfinite(v).all() or not np.isfinite(u).all():
        raise ValueError('missing or invalid samples')
    means = u[:end].reshape(-1, STEP).mean(axis=1)
    return np.column_stack((v[:end:STEP], means)), v[STEP:end+1:STEP]


def trial(name, field, axis):
    with (ROOT/'raw'/name).open() as stream:
        rows = list(csv.DictReader(stream))
    def col(key):
        return np.array([float(row[key]) for row in rows])
    t = col('sec')
    if np.any(np.diff(t) <= 0) or np.max(np.diff(t)) > .2:
        raise ValueError('trial timestamps are not continuous')
    grid = np.arange(t[0], t[-1], .05)
    commands = np.column_stack([col('f'+str(i)) for i in range(1, 5)])
    prev = np.searchsorted(t, grid, side='right') - 1
    return samples(np.interp(grid, t, col(field)), commands[prev] @ MIX[axis])


def evaluate(model, data):
    x, y = data
    def rmse(error):
        return float(np.sqrt(np.mean(error**2)))
    predicted, baseline = rmse(x @ model - y), rmse(x[:, 0] - y)
    if not predicted < baseline:
        raise ValueError('model failed to beat constant velocity')
    return predicted, baseline


def fit():
    rows = np.loadtxt(ROOT/'zigzag.csv', delimiter=',', skiprows=1)
    if not np.allclose(np.diff(rows[:, 0]), .05):
        raise ValueError('expected 20 Hz')
    u = rows[:, 4:] @ MIX.T
    models = []
    for i, name in enumerate(('surge', 'sway', 'yaw')):
        v = rows[:, i+1]
        split = int(.7 * len(v))
        x, y = samples(v[:split], u[:split, i])
        model, _, rank, _ = np.linalg.lstsq(x, y, rcond=None)
        if rank != 2 or not 0 < model[0] < 1 or model[1] <= 0:
            raise ValueError('invalid response model')
        models.append(model)
        print(name, 'a, b', model, 'training max |velocity|', max(abs(x[:, 0])))
        print('holdout RMSE vs constant velocity', evaluate(model, samples(v[split:], u[split:, i])))
    print('8 m round trip', evaluate(models[0], trial('x_trial_1798356025627904812.csv', 'speed_x_m_s', 0)))
    print('angle verification', evaluate(models[2], trial('observed_1798354325462929055.csv', 'yaw_rate_rad_s', 2)))
    return np.array(models)


if __name__ == '__main__':
    fitted = fit()
    config = ROOT.parents[2]/'src/control/thruster_controller/config/config_agx.yaml'
    params = yaml.safe_load(config.read_text())['thruster_controller_node']['ros__parameters']
    model = params['control']['pool_response']
    np.testing.assert_allclose(fitted.T, [model['retention'], model['input_gain']], rtol=0, atol=5e-9)
