"""Run with /usr/bin/python3 -s check_matching.py [survey.pcd]."""
from pathlib import Path
import sys
import tempfile

import numpy as np
from matching import Survey, apply, project

assert project({'preparation': True})['preparation']
assert project({'tracker': 'pp'})['tracker'] == 'pp'
rng = np.random.default_rng(126)
with tempfile.TemporaryDirectory() as directory:
    if len(sys.argv)>1:
        path = Path(sys.argv[1])
    else:
        path = Path(directory)/'test.pcd'
        with path.open('wb') as f:
            f.write(b'FIELDS x y z\nTYPE F F F\nSIZE 4 4 4\nCOUNT 1 1 1\nPOINTS 12000\nDATA binary\n')
            rng.uniform([-12,-12,0], [12,12,4], (12000,3)).astype('<f4').tofile(f)
    survey = Survey(path, [0,0,0,0])
    points = survey.tree.data
    part = points[(points[:,0]<9)&(points[:,1]<14)]
    original = part[::max(1,len(part)//4000)]
    source = apply(original, [.20,-.15,.08,.03]) + rng.normal(0,.015,original.shape)
    result = survey.match(source)
    assert result
    error = np.linalg.norm(apply(source,result['pose'])-original, axis=1)
    print(result, 'median point error (m)', np.median(error))
    assert np.median(error)<.05
    assert not survey.match(source+500)
    assert not survey.match(np.zeros((200,3)))
    assert not survey.match(source[:50])
    assert 'boat' not in project(dict(boat=[1,2,3,0]))
    mapped = project(dict(match=result, boat=[*source[0],.03], plan=source[:5].tolist()))
    assert np.linalg.norm(mapped['boat'][:3]-original[0])<.1
    assert abs(mapped['boat'][3])<.005
    survey.set_seed(None)
    assert survey.match(source) is None
    survey.set_seed([0,0,0,0])
    assert survey.match(source)
    rgb = Path(directory)/'test.rgb.npy'
    colors = np.full(points.shape, 42, dtype=np.uint8)
    colors[0] = [150,135,205]
    np.save(rgb, colors)
    survey.load_rgb(rgb)
    assert survey.preview[-1][3:] == [42,42,42]
    packed = np.frombuffer(survey.splats, dtype='<f4').reshape(-1,5)
    np.testing.assert_allclose(packed[:,:3], points[1:], atol=1e-5)
    assert np.all((packed[:,3]>=.035) & (packed[:,3]<=.12))
    assert (packed.view(np.uint8)[:,16:19] == 42).all()
    np.save(rgb, np.zeros((1,3), dtype=np.uint8))
    try:
        survey.load_rgb(rgb)
    except ValueError:
        pass
    else:
        raise AssertionError('Mismatched colors accepted')
