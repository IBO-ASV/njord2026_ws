#!/usr/bin/env python3
"""Fit velocity_dot = A velocity + B applied_duty + bias from a CSV log.

The tool never commands motors. Three inputs are J5/J4/J3; four inputs can
be normalized thruster commands. It does not identify physical motor constants.
"""
import argparse
import csv
import hashlib
import json
import sys

import numpy as np

COLUMNS = ('time_s', 'vx', 'vy', 'wz', 'duty_1', 'duty_2', 'duty_3')


def _windows(path, window, delay, input_count, max_input):
    columns = COLUMNS + (('duty_4',) if input_count == 4 else ())
    with open(path, newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None or not set(columns).issubset(reader.fieldnames):
            raise ValueError('CSV must contain: ' + ', '.join(columns))
        data = np.array([[float(row[column]) for column in columns] for row in reader], dtype=float)
    if data.ndim != 2 or len(data) < max(100, window + delay + 20) or not np.isfinite(data).all():
        raise ValueError('need at least 100 finite rows')
    t, velocity, duty = data[:, 0], data[:, 1:4], data[:, 4:4 + input_count]
    if np.any(np.diff(t) <= 0) or np.max(np.abs(duty)) > max_input + 1e-6:
        raise ValueError('timestamps must increase and applied inputs must remain within the selected limit')
    dt = np.diff(t)
    if np.max(dt) > np.median(dt) * 2.0 or np.min(dt) < np.median(dt) * 0.5:
        raise ValueError('resample data to approximately uniform timestamps before fitting')
    # Integral balance over non-overlapping intervals. Avoid differentiating
    # individual noisy odometry samples; duty is zero-order held.
    x_rows, y_rows = [], []
    for left in range(delay, len(t) - window, window):
        right = left + window
        interval_dt = np.diff(t[left:right + 1])
        duration = t[right] - t[left]
        mean_velocity = np.sum(
            0.5 * (velocity[left:right] + velocity[left + 1:right + 1]) *
            interval_dt[:, None], axis=0) / duration
        mean_input = np.sum(
            duty[left - delay:right - delay] * interval_dt[:, None], axis=0) / duration
        x_rows.append(np.concatenate((mean_velocity, mean_input)))
        y_rows.append((velocity[right] - velocity[left]) / duration)
    x = np.asarray(x_rows)
    acceleration = np.asarray(y_rows)
    if len(x) < 2 * (4 + input_count):
        raise ValueError('not enough non-overlapping integration windows')
    return x, acceleration, float(np.median(dt))


def fit(path, window, delay, train_fraction, input_count=3, max_input=0.5, holdout=None):
    if input_count not in (3, 4) or not np.isfinite(max_input) or max_input <= 0:
        raise ValueError('input count must be 3 or 4 and max input positive')
    if window < 1 or delay < 0 or not 0.5 <= train_fraction < 0.9:
        raise ValueError('window must be positive, delay nonnegative, train fraction in [0.5, 0.9)')
    x, acceleration, sample_period = _windows(path, window, delay, input_count, max_input)
    with open(path, 'rb') as stream:
        training_hash = hashlib.file_digest(stream, 'sha256').hexdigest()
    if holdout:
        with open(holdout, 'rb') as stream:
            holdout_hash = hashlib.file_digest(stream, 'sha256').hexdigest()
        if training_hash == holdout_hash:
            raise ValueError('holdout must be a separate experiment, not the training file')
        validation_x, validation_y, holdout_period = _windows(
            holdout, window, delay, input_count, max_input)
        if abs(holdout_period - sample_period) > sample_period * 0.05:
            raise ValueError('training and holdout sample periods must agree within 5%')
        split = len(x)
    else:
        holdout_hash = None
        split = int(len(x) * train_fraction)
        validation_x, validation_y = x[split:], acceleration[split:]
    mean = x[:split].mean(axis=0)
    scale = x[:split].std(axis=0)
    if np.any(scale < 1e-6):
        raise ValueError('insufficient independent excitation of velocity or a wheel duty')
    scaled = (x - mean) / scale
    train = np.column_stack((scaled[:split], np.ones(split)))
    rank = np.linalg.matrix_rank(train)
    condition = np.linalg.cond(train)
    if rank != 4 + input_count or not np.isfinite(condition) or condition > 1000:
        raise ValueError(f'input data not independently excited (rank={rank}, condition={condition:.2g})')
    coef = np.linalg.lstsq(train, acceleration[:split], rcond=None)[0]
    weights = coef[:-1] / scale[:, None]
    bias = coef[-1] - mean @ weights
    a = weights[:3].T
    b = weights[3:].T
    prediction = validation_x @ weights + bias
    rmse = np.sqrt(np.mean((prediction - validation_y) ** 2, axis=0))
    b_condition = float(np.linalg.cond(b))
    if not np.isfinite(b_condition) or b_condition > 1000:
        raise ValueError(f'fitted B is singular or ill-conditioned: {b_condition:.2g}')
    return {'identified_a': a.flatten().tolist(), 'identified_b': b.flatten().tolist(),
            'identified_bias': bias.tolist(), 'validation_rmse': rmse.tolist(),
            'regressor_condition': float(condition), 'b_condition': b_condition,
            'training_window_mean_velocity_abs_max': np.max(np.abs(x[:split, :3]), axis=0).tolist(),
            'training_window_mean_input_abs_max': np.max(np.abs(x[:split, 3:]), axis=0).tolist(),
            'input_count': input_count, 'max_input': max_input, 'train_samples': split, 'validation_samples': len(validation_x),
            'validation_kind': 'independent_file' if holdout else 'same_run_time_split',
            'training_sha256': training_hash, 'holdout_sha256': holdout_hash,
            'median_sample_period_s': sample_period, 'delay_samples': delay,
            'integration_window_samples': window}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_path')
    parser.add_argument('--holdout', help='independent CSV experiment for validation')
    parser.add_argument('--input-count', type=int, choices=(3, 4), default=3)
    parser.add_argument('--max-input', type=float, default=0.5)
    parser.add_argument('--window', type=int, default=5, help='non-overlapping integration window in samples')
    parser.add_argument('--delay-samples', type=int, default=0, help='input-to-acceleration delay in samples')
    parser.add_argument('--train-fraction', type=float, default=0.7)
    args = parser.parse_args()
    try:
        print(json.dumps(fit(args.csv_path, args.window, args.delay_samples, args.train_fraction, args.input_count, args.max_input, args.holdout), indent=2))
    except (ValueError, OSError, np.linalg.LinAlgError) as exc:
        print(f'identification failed: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
