import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial import cKDTree


path = Path(__file__).parents[1] / 'scripts/pool_map_heading.py'
spec = importlib.util.spec_from_file_location('pool_map_heading', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_registration_uses_survey_axes_and_rejects_unmatched_scan():
    rng = np.random.default_rng(204)
    scan = rng.uniform([-13, -9, -1], [17, 14, 4], (600, 3))
    xy = np.array([4., 11.])
    angle = math.radians(65)
    target = scan.copy()
    target[:, :2] = scan[:, :2] @ [[math.cos(angle), math.sin(angle)],
                                     [-math.sin(angle), math.cos(angle)]] + xy
    pool = module.PoolMap.__new__(module.PoolMap)
    pool.yaw = math.radians(-26.932)
    pool.tree = cKDTree(target)
    heading, overlap, _, _ = pool.match(scan, xy)
    assert abs(module.wrap(heading - angle - pool.yaw)) < math.radians(.5)
    assert overlap > .95
    with pytest.raises(ValueError, match='ambiguous'):
        pool.match(scan, xy + 150)
