"""Read-only, gravity-aligned odom -> survey registration for the MR display."""
import math
import numpy as np
from scipy.spatial import cKDTree


def read_pcd(path):
    with open(path, 'rb') as f:
        header = {}
        for _ in range(64):
            line = f.readline(4096).decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            key, value = line.split(maxsplit=1)
            header[key] = value.split()
            if key == 'DATA':
                break
        if any(header.get(k) != v.split() for k, v in {
                'FIELDS':'x y z', 'SIZE':'4 4 4', 'TYPE':'F F F', 'COUNT':'1 1 1',
                'DATA':'binary'}.items()):
            raise ValueError('Expected binary float32 XYZ map.pcd')
        points = np.fromfile(f, dtype='<f4').reshape(-1, 3)
        if len(points) != int(header['POINTS'][0]):
            raise ValueError('Truncated map.pcd')
        points = points[np.isfinite(points).all(axis=1)]
        if len(points) < 100:
            raise ValueError('Insufficient map points')
        return points.astype(float)


def apply(points, pose):
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(points) @ [[c,s,0],[-s,c,0],[0,0,1]] + [x,y,z]


class Survey:
    def __init__(self, path, seed):
        points = read_pcd(path)
        self.tree = cKDTree(points)
        self.splats = b""
        self.preview = points[::math.ceil(len(points)/18000)].round(3).tolist()
        self.set_seed(seed)

    def load_rgb(self, path):
        colors = np.load(path, allow_pickle=False)
        if colors.shape != self.tree.data.shape or colors.dtype != np.uint8:
            raise ValueError('Expected one RGB triplet per survey point')
        step = math.ceil(len(colors)/18000)
        self.preview = [p+c for p,c in zip(self.preview, colors[::step].tolist())]

        # color.py reserves lavender for points without a matching ZED pixel.
        seen = (colors != [150,135,205]).any(axis=1)
        points = self.tree.data[seen]
        if len(points):
            # Four float32 values per point: XYZ and the Gaussian sigma in metres,
            # followed by RGB bytes and one padding byte.
            distance = cKDTree(points).query(points, k=[5])[0][:,0]
            records = np.zeros((len(points), 5), dtype='<f4')
            records[:,:3] = points
            records[:,3] = np.clip(distance*.6, .035, .12)
            records.view(np.uint8)[:,16:19] = colors[seen]
            self.splats = records.tobytes()

    def set_seed(self, seed):
        self.seed = seed
        self.pose = None if seed is None else np.array([*seed[:3], math.radians(seed[3])])
        if self.pose is not None and not np.isfinite(self.pose).all():
            raise ValueError('Invalid initial pose')

    def match(self, cloud):
        if self.pose is None or len(cloud) < 100:
            return None
        pose = self.pose.copy()
        source = np.asarray(cloud)
        for i in range(35):
            aligned = apply(source, pose)
            dist, idx = self.tree.query(aligned)
            keep = dist < (.75 if i < 15 else .35)
            if keep.sum() < max(100, .45*len(source)):
                return None
            a, b = source[keep], self.tree.data[idx[keep]]
            ac, bc = a.mean(0), b.mean(0)
            u, v = (a-ac)[:,:2], (b-bc)[:,:2]
            if np.linalg.eigvalsh(u.T@u/len(u))[0] < .25:
                return None
            yaw = math.atan2(u[:,0]@v[:,1]-u[:,1]@v[:,0], (u*v).sum())
            delta = math.remainder(yaw-pose[3], math.tau)
            updated = np.array([*(bc-apply(ac, (0,0,0,yaw))), pose[3]+delta])
            change = np.linalg.norm(updated-pose)
            pose = updated
            if i >= 15 and change < .0005:
                break
        distances = self.tree.query(apply(source, pose))[0]
        inliers = distances < .25
        if inliers.mean() < .55:
            return None
        rmse = float(np.sqrt(np.mean(distances[inliers]**2)))
        if (rmse > .13 or change > .015 or abs(pose[3]-self.pose[3]) > math.radians(12)
                or np.linalg.norm(pose[:3]-self.pose[:3]) > 1):
            return None
        self.pose = pose
        return dict(pose=pose.tolist(), rmse=round(rmse,3), overlap=round(float(inliers.mean()),3))


def project(data):
    """Never mix unregistered odom data with fixed survey coordinates."""
    result = {k:data[k] for k in ('fix','battery','heading','front','rear','mission','control','health','tracker','transitInput','preparation') if k in data}
    result['survey'] = True
    match = data.get('match')
    if not match:
        return result
    pose = match['pose']
    result['match'] = match
    for key in ('cloud','plan','trail'):
        if data.get(key):
            result[key] = apply(data[key], pose).round(3).tolist()
    if 'boat' in data:
        if 'attitude' in data:
            result['attitude'] = data['attitude']
        x,y,z,yaw = data['boat']
        result['boat'] = [*apply([x,y,z], pose), math.remainder(yaw+pose[3], math.tau)]
    return result
