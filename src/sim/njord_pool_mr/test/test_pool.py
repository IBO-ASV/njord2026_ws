from pathlib import Path

import numpy as np
import pytest

from njord_pool_mr.model import clearance, pose, read, scan, shape, validate
from njord_pool_mr.survey import fit

CFG = Path(__file__).resolve().parents[1] / "config"


@pytest.mark.parametrize("task", [1, 2, 3])
def test_examples(task):
    pool = read(CFG / "pool.yaml")
    scene = read(CFG / f"task{task}.yaml")
    validate(pool, scene)
    scene["objects"][0]["xy"] = [0, 0]
    with pytest.raises(ValueError):
        validate(pool, scene)


def test_fit():
    pts = [[3, 4], [3, 29], [-9, 29], [-9, 4]]
    pool = fit(pts, "odom", 0.1)
    assert pool["yaw_deg"] == 90
    assert pool["origin"] == [3, 4, 0]
    assert pool["size"] == [25, 12]
    with pytest.raises(ValueError):
        fit(pts[::-1], "map", 0.1)
    pts[-1][0] += 1
    with pytest.raises(ValueError):
        fit(pts, "map", 0.1)


def test_vessel():
    obj = read(CFG / "task2.yaml")["objects"][0]
    assert np.allclose(pose(obj, 5)[0], [12, 4])
    assert np.allclose(pose(obj, 50)[0], obj["end"])


def test_occlusion():
    a, b = [shape({"type": "dock", "xy": [x, 0], "size": [1, 2]}, 0) for x in [3, 6]]
    xyz = scan([b, a], np.zeros(2))
    assert np.allclose(xyz[:, 0], 2.5)
    assert clearance(a, [3, 0]) == 0
    assert clearance(a, [0, 0]) == 2.5
    assert scan([], np.zeros(2)).shape == (0, 3)


def test_colored_ply(tmp_path):
    import struct

    from njord_pool_mr.editor import background

    path = tmp_path / "colored.ply"
    path.write_bytes(
        b"ply\nformat binary_little_endian 1.0\nelement vertex 1\n"
        b"property float x\nproperty float y\nproperty float z\n"
        b"property uchar red\nproperty uchar green\nproperty uchar blue\n"
        b"end_header\n" + struct.pack("<fffBBB", 1.0, 3.0, 4.0, 255, 0, 0)
    )
    xy, rgb = background(path, {"origin": [1, 1, 0], "yaw_deg": 90})
    assert np.allclose(xy, [[2, 0]])
    assert np.allclose(rgb, [[1, 0, 0]])
