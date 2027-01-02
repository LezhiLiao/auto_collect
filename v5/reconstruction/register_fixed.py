"""Estimate an unmarked fixed camera pose from a fresh, stationary scene."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np

# Exploratory checks, recorded with the outcome. Never adjusted from validation.
GATES = dict(min_train=3, min_validation=2, min_train_baseline_m=.04, min_distinct_pose_m=.01,
             min_distinct_pose_deg=3, ratio=.8, pnp_px=3., min_inliers=24, min_per_view=6,
             hull_fraction=.08, min_3d_sigma_m=.005, validation_gate_px=4.,
             min_val_support=10, min_val_fraction=.25, min_dense_pixels=500,
             median_z_m=.015, p90_z_m=.05)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def save(p, obj):
    tmp = p.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    tmp.replace(p)


def rigid(m):
    t = np.asarray(m, float)
    require(t.shape == (4, 4) and np.isfinite(t).all() and np.allclose(t[3], [0, 0, 0, 1]), 'invalid pose')
    r = t[:3, :3]
    require(np.allclose(r.T @ r, np.eye(3), atol=1e-5) and np.linalg.det(r) > 0, 'improper rotation')
    return t


def transform(t, points):
    return points @ t[:3, :3].T + t[:3, 3]


def undistort(xy, model, coeffs):
    """Raw normalized pixels to CV optical rays, including RealSense inverse Brown."""
    xy = np.asarray(xy, dtype=float).reshape(-1, 2)
    if not np.any(coeffs):
        return xy
    if model == 'brown_conrady':
        return cv2.undistortPoints(xy[:, None], np.eye(3), coeffs).reshape(-1, 2)
    require(model == 'inverse_brown_conrady', 'nonzero distortion with unknown model')
    k1, k2, p1, p2, k3 = coeffs
    x0, y0 = xy.T
    x, y = x0, y0
    for _ in range(10):
        r = x*x + y*y
        d = 1 + r*(k1 + r*(k2 + r*k3))
        u, v = x*d, y*d
        x = (x0 - 2*p1*u*v - p2*(r + 2*u*u)) / d
        y = (y0 - 2*p2*u*v - p1*(r + 2*v*v)) / d
    return np.column_stack((x, y))


class View:
    def __init__(self, root, data, files, fixed=False):
        self.root, self.data, self.files = root, data, files
        self.id = 'fixed' if fixed else str(data['id'])
        self.f = np.array([data['fx'], data['fy']], dtype=float)
        self.c = np.array([data['cx'], data['cy']], dtype=float)
        self.dist = np.asarray(data['dist'], float)
        self.model = data['lens'].lower().split('.')[-1]
        require(self.model in ('none', 'brown_conrady', 'inverse_brown_conrady'), 'unsupported lens')
        if self.model=='none' and self.dist.size==0:
            self.dist=np.zeros(5)
        require(self.dist.shape == (5,) and np.isfinite(self.dist).all(), 'expected five coefficients')
        require(self.model != 'none' or not np.any(self.dist), 'pinhole coefficients must be zero')
        self.K = np.array([[self.f[0], 0, self.c[0]], [0, self.f[1], self.c[1]], [0, 0, 1.]])
        self.gray = self.load('color', cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
        h, w = self.gray.shape
        require(np.isfinite(self.K).all() and (self.f > 0).all() and (self.c >= 0).all()
                and (self.c < [w, h]).all(), 'invalid intrinsics')
        self.mask = np.ones((h, w), bool)
        if data.get('valid_mask'):
            a = self.load('valid_mask', cv2.IMREAD_UNCHANGED)
            require(a.shape == (h, w), 'invalid mask')
            self.mask = a > 0
        if not fixed:
            self.T = rigid(data['T_base_camera'])
            self.read_depth()

    def load(self, tag, code):
        path = (self.root / self.data[tag]).resolve(strict=True)
        require(path.is_relative_to(self.root) and path.is_file(), 'input outside run directory')
        h = sha(path)
        if tag != 'valid_mask':
            require(h not in self.files.values(), 'duplicate image or depth across observations')
        self.files[str(path.relative_to(self.root))] = h
        a = cv2.imread(str(path), code)
        require(a is not None, 'cannot read ' + tag)
        return a

    def read_depth(self):
        require(self.data.get('depth_aligned_to_color', True) is True, 'only aligned depth accepted')
        z = self.load('depth', cv2.IMREAD_UNCHANGED)
        scale = float(self.data['units'])
        require(0 < scale < .01 and z.shape == self.gray.shape and z.dtype == np.uint16, 'expected aligned z16')
        self.z = z.astype(np.float32) * scale
        self.zgood = self.mask & (self.z > .08) & (self.z < 3.0)
        kernel = np.ones((5, 5), np.uint8)
        span = cv2.dilate(self.z, kernel) - cv2.erode(self.z, kernel)
        self.zgood &= (span < .015 + .012*self.z)
        self.z = cv2.medianBlur(self.z, 5)

    def rays(self, pixels):
        return undistort((pixels - self.c) / self.f, self.model, self.dist)

    def project_raw(self, points):
        xy = points[:, :2] / points[:, 2:3]
        uv = xy.copy()
        if np.any(self.dist):
            for _ in range(12):
                uv += xy - undistort(uv, self.model, self.dist)
            err = np.max(np.abs(undistort(uv, self.model, self.dist)-xy)*self.f, axis=1)
            uv[~np.isfinite(err) | (err > .05)] = np.nan
        return uv*self.f + self.c

    def backproject(self, pixels):
        x, y = np.rint(pixels).astype(int).T
        return transform(self.T, np.column_stack((self.rays(pixels), np.ones(len(x)))) * self.z[y, x, None])

    def features(self):
        keypoints, desc = cv2.SIFT_create(nfeatures=4500, contrastThreshold=.018).detectAndCompute(
            self.gray, self.mask.astype('uint8')*255)
        if desc is None:
            return np.empty((0, 2)), np.empty((0, 128), 'f')
        return np.array([p.pt for p in keypoints]), np.sqrt(desc / (desc.sum(1, keepdims=True)+1.e-8))


def matches(w, fixed, target):
    src, a = w.features()
    dst, b = target
    if min(len(a), len(b)) < 2:
        return np.empty((0, 5))
    bf = cv2.BFMatcher(cv2.NORM_L2)

    def mutual(left, right):
        return {m.queryIdx: m.trainIdx for m, n in bf.knnMatch(left, right, k=2)
                if m.distance < GATES['ratio'] * n.distance}
    rev = mutual(b, a)
    ij = [(i, j) for i, j in mutual(a, b).items() if rev.get(j) == i]
    if not ij:
        return np.empty((0, 5))
    i, j = np.array(ij).T
    p = src[i]
    x, y = np.rint(p).astype(int).T
    good = w.zgood[y, x]
    if not good.any():
        return np.empty((0, 5))
    # Unique 4-pixel cells limit duplicate SIFT orientations.
    p, q = p[good], dst[j[good]]
    _, keep = np.unique(np.floor(q/4), axis=0, return_index=True)
    return np.column_stack((w.backproject(p[keep]), fixed.rays(q[keep])*fixed.f + fixed.c))


def errors(a, t, fixed):
    xyz = transform(t, a[:, :3])
    uv = xyz[:, :2] / np.maximum(xyz[:, 2:3], 1.e-8) * fixed.f + fixed.c
    e = np.linalg.norm(uv - a[:, 3:], axis=1)
    e[xyz[:, 2] <= .05] = np.inf
    return e


def estimate(groups, fixed):
    a = np.vstack(list(groups.values()))
    require(len(a) >= GATES['min_inliers'], 'insufficient RGB feature correspondences with wrist depth')
    xyz, uv = np.ascontiguousarray(a[:, :3]), np.ascontiguousarray(a[:, 3:])
    ok, r, t, support = cv2.solvePnPRansac(xyz, uv, fixed.K, None, iterationsCount=5000,
        reprojectionError=GATES['pnp_px'], confidence=.999, flags=cv2.SOLVEPNP_AP3P)
    require(ok and support is not None and len(support) >= 6, 'no reliable fixed pose from PnP')
    idx = support.ravel()
    for _ in range(3):
        r, t = cv2.solvePnPRefineLM(xyz[idx], uv[idx], fixed.K, None, r, t)
        tf = np.eye(4)
        tf[:3, :3], tf[:3, 3] = cv2.Rodrigues(r)[0], t.ravel()
        rigid(tf)
        e = errors(a, tf, fixed)
        idx = np.flatnonzero(e <= GATES['pnp_px'])
        require(len(idx) >= GATES['min_inliers'], 'insufficient PnP inliers')
    n = len(np.unique(np.floor(uv[idx]/4), axis=0))
    area = cv2.contourArea(cv2.convexHull(uv[idx].astype('f'))) / fixed.gray.size
    smallest = np.linalg.svd(xyz[idx] - xyz[idx].mean(0), compute_uv=False)[-1] / np.sqrt(len(idx))
    stats = {k: int((errors(m, tf, fixed) <= GATES['pnp_px']).sum()) for k, m in groups.items()}
    require(n >= GATES['min_inliers'] and area >= GATES['hull_fraction'], 'sparse or concentrated fixed-camera support')
    require(smallest >= GATES['min_3d_sigma_m'], 'near-planar 3D correspondences')
    require(sum(v >= GATES['min_per_view'] for v in stats.values()) >= GATES['min_train'], 'few supporting wrist views')
    return tf, dict(matches=len(a), inliers=len(idx), support_by_frame=stats, unique_cells=n,
                    fixed_hull_fraction=area, smallest_sigma_m=float(smallest),
                    median_inlier_px=float(np.median(e[idx])))


def depth_check(w, fixed, tf):
    # A sparse z-buffer preserves the nearest independently observed surface per pixel.
    y, x = np.where(w.zgood[::4, ::4])
    p = transform(tf, w.backproject(np.column_stack((x*4, y*4))))
    p = p[p[:, 2] > .08]
    h, width = fixed.z.shape
    norm = p[:, :2] / p[:, 2:3]
    p = p[(np.abs(norm) < ([width, h]/fixed.f + .2)).all(1)]
    uv = np.rint(fixed.project_raw(p))
    keep = np.all((uv >= 0) & (uv < [width, h]), axis=1)
    xx, yy = uv[keep].astype(int).T
    z = np.full(fixed.z.shape, np.inf, np.float32)
    np.minimum.at(z, (yy, xx), p[keep, 2])
    valid = fixed.zgood & np.isfinite(z)
    err = (z[valid] - fixed.z[valid]).astype(float)
    n = len(err)
    if not n:
        return dict(pixels=0, passed=False)
    med, q90 = np.percentile(np.abs(err), [50, 90])
    return dict(pixels=n, median_abs_z_m=float(med), p90_abs_z_m=float(q90),
                bias_m=float(np.median(err)), passed=bool(n >= GATES['min_dense_pixels']
                and med <= GATES['median_z_m'] and q90 <= GATES['p90_z_m']))


def separated(t, u):
    delta = np.linalg.norm(t[:3, 3]-u[:3, 3])
    degrees = np.degrees(np.arccos(np.clip((np.trace(t[:3, :3].T @ u[:3, :3])-1)/2, -1, 1)))
    return delta >= GATES['min_distinct_pose_m'] or degrees >= GATES['min_distinct_pose_deg']


def run(manifest, out):
    cv2.setNumThreads(2)
    cv2.setRNGSeed(352)
    manifest = Path(manifest).resolve(strict=True)
    out = Path(out)
    out.mkdir(exist_ok=False, parents=True)
    files = {}
    report = dict(passed=False, reasons=[], gates=GATES, opencv=cv2.__version__, files_sha256=files,
                  manifest_sha256=sha(manifest), solver_sha256=sha(Path(__file__)), scope='offline single-scene registration, no device authorization')
    try:
        data = json.loads(manifest.read_text())
        require(isinstance(data, dict) and all(isinstance(data[k], str) and data[k].strip()
                for k in ('run_id', 'phase')), 'run_id and phase required')
        require(not any(k in data['fixed'] for k in ('T_base_camera', 'T_base_fixed', 'T_fixed_base')),
                'fixed pose must be unknown')
        require(not any(k in data for k in ('T_base_fixed', 'T_fixed_base')), 'no external fixed pose accepted')
        report.update(run_id=data['run_id'], phase=data['phase'])
        rows = data['wrist']
        require(all(r['role'] in ('train', 'validation') for r in rows), 'unexpected split')
        require(len({str(r['id']) for r in rows}) == len(rows), 'duplicate frame ID')
        require(all(str(r['id']).strip() for r in rows), 'empty frame ID')
        train = [r for r in rows if r['role'] == 'train']
        val = [r for r in rows if r['role'] == 'validation']
        require(len(train) >= GATES['min_train'] and len(val) >= GATES['min_validation'], 'need 3 train + 2 validation poses')
        root = manifest.parent
        fixed = View(root, data['fixed'], files, fixed=True)
        target = fixed.features()
        poses = []
        groups = {}
        for row in train:
            w = View(root, row, files)
            require(all(separated(w.T, t) for t in poses), 'repeated training pose')
            poses.append(w.T)
            groups[w.id] = matches(w, fixed, target)
        baseline = max(np.linalg.norm(a[:3, 3]-b[:3, 3]) for a in poses for b in poses)
        require(baseline >= GATES['min_train_baseline_m'], 'insufficient train baseline')
        report['train_matches'] = {key: len(m) for key, m in groups.items()}
        tf, train_stats = estimate(groups, fixed)
        report['train'] = train_stats
        candidate = dict(T_base_fixed=np.linalg.inv(tf).tolist(), T_fixed_base=tf.tolist(),
                         status='unvalidated', solver='RootSIFT + AP3P RANSAC + LM', train=train_stats)
        save(out / 'candidate.json', candidate)
        report['candidate_sha256'] = sha(out / 'candidate.json')
        # Freeze first. Neither fixed depth nor validation imagery enters the solver.
        fixed.read_depth()
        check = report['validation'] = {}
        for row in val:
            w = View(root, row, files)
            require(all(separated(w.T, t) for t in poses), 'validation pose overlaps another observation')
            poses.append(w.T)
            m = matches(w, fixed, target)
            groups[w.id] = m
            e = errors(m, tf, fixed)
            hit = int((e <= GATES['validation_gate_px']).sum())
            depth = depth_check(w, fixed, tf)
            good = hit >= GATES['min_val_support'] and hit >= GATES['min_val_fraction']*len(e) and depth['passed']
            check[w.id] = dict(matches=len(e), support=hit, fraction=hit/max(1, len(e)), depth=depth, passed=good)
            if not good:
                report['reasons'].append('validation rejected: ' + w.id)
        with (out / 'matches.csv').open('w', newline='') as f:
            table = csv.writer(f)
            table.writerow(('role','frame','base_x_m','base_y_m','base_z_m','rectified_u','rectified_v','error_px'))
            for k, m in groups.items():
                for p, err in zip(m, errors(m, tf, fixed)):
                    table.writerow(('validation' if k in check else 'train', k, *p, err))
        require(sha(manifest) == report['manifest_sha256'], 'manifest changed during audit')
        require(all(sha(root / k) == v for k,v in files.items()), 'input changed during audit')
        require(sha(out / 'candidate.json') == report['candidate_sha256'], 'candidate changed')
        if not report['reasons']:
            report.update(passed=True, T_base_fixed=candidate['T_base_fixed'], T_fixed_base=candidate['T_fixed_base'])
    except (OSError, KeyError, IndexError, TypeError, ValueError, cv2.error, np.linalg.LinAlgError) as exc:
        report['reasons'].append(str(exc))
    save(out / 'result.json', report)
    return report


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('manifest', type=Path)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    result = run(args.manifest, args.out)
    print(json.dumps({key: result[key] for key in ('passed', 'reasons')}))
    raise SystemExit(0 if result['passed'] else 2)
