"""Procedural RGB-D test fixture. No data files, hardware or scene-specific assets required."""
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

from .register_fixed import run, undistort


def scene(p, runtime=False):
    rng = np.random.default_rng(2406)
    height, width = 360, 480
    fx, fy, cx, cy = 405, 406, 239., 181.
    # Independent textured front and rear planes in the test world.
    tex = [cv2.GaussianBlur(rng.integers(0, 256, (880, 1180), np.uint8), (3, 3), .65) for _ in range(2)]
    x, y = np.meshgrid((np.arange(width)-cx)/fx, (np.arange(height)-cy)/fy)
    rays = np.stack([x, y, np.ones_like(y)], axis=-1)

    def frame(i, t, rot):
        T = np.eye(4)
        T[:3, :3] = cv2.Rodrigues(np.array(rot, dtype='d'))[0]
        T[:3, 3] = t
        directions = rays @ T[:3, :3].T
        im, z = np.zeros((height, width), np.uint8), np.zeros((height, width))
        for j, plane in enumerate([1.1, .85]):
            depth = (plane - t[2]) / directions[:, :, 2]
            pts = depth[:, :, None]*directions + t
            a, b = pts[:, :, 0], pts[:, :, 1]
            valid = np.ones_like(z, bool) if not j else (abs(a-.03) < .18) & (abs(b+.01) < .21)
            rgb = cv2.remap(tex[j], (a*460+590).astype('f'), (b*460+440).astype('f'), cv2.INTER_LINEAR)
            im[valid] = rgb[valid]
            z[valid] = depth[valid]
        name, d = f'{i}.png', f'{i}_z.png'
        assert cv2.imwrite(str(p/name), im)
        assert cv2.imwrite(str(p/d), np.rint(z*1000).astype('uint16'))
        rec = dict(id=str(i), color=name, depth=d, fx=fx, fy=fy, cx=cx, cy=cy, lens='none',
                   dist=[0]*5, units=.001, depth_aligned_to_color=True)
        return rec, T

    fixed, truth = frame('fixed', [.034, -.028, .038], [.046, -.025, .012])
    wrist = []
    trajectory = np.linspace(-.095, .095, 12) if runtime else [-.093, .045, .116, -.044, .078]
    for i, x0 in enumerate(trajectory):
        r, t = frame(i, [x0, .038*(-1)**i, .015*i], [.018*(i-2), -.34*x0, .03*i])
        r.update(T_base_camera=t.tolist(), role='train' if i < 3 else 'validation')
        wrist.append(r)
    manifest = p/'manifest.json'
    manifest.write_text(json.dumps(dict(run_id='synthetic', phase='registration', fixed=fixed, wrist=wrist)))
    return manifest, truth


class TestRegistration(unittest.TestCase):
    def test_recovery_and_depth_isolation(self):
        with tempfile.TemporaryDirectory(dir='/dev/shm') as tmp:
            p = Path(tmp)
            manifest, truth = scene(p)
            a = run(manifest, p/'good')
            self.assertTrue(a['passed'], a)
            pose = np.asarray(a['T_base_fixed'])
            self.assertLess(np.linalg.norm(pose[:3, 3]-truth[:3, 3]), .01)
            self.assertLess(np.linalg.norm(cv2.Rodrigues(pose[:3, :3].T@truth[:3, :3])[0]), .012)
            z = cv2.imread(str(p/'fixed_z.png'), -1)
            cv2.imwrite(str(p/'fixed_z.png'), z + 90)
            b = run(manifest, p/'wrong_depth')
            self.assertFalse(b['passed'])
            self.assertNotIn('T_base_fixed', b)
            self.assertEqual(a['candidate_sha256'], b['candidate_sha256'])
            self.assertTrue(all(not x['depth']['passed'] for x in b['validation'].values()))

    def test_split_and_bad_pose(self):
        with tempfile.TemporaryDirectory(dir='/dev/shm') as tmp:
            p = Path(tmp)
            manifest, _ = scene(p)
            x = json.loads(manifest.read_text())
            x['wrist'][-1]['role'] = 'heldout'
            manifest.write_text(json.dumps(x))
            self.assertFalse(run(manifest, p/'wrong_split')['passed'])
            x['wrist'][-1]['role'] = 'validation'
            x['wrist'][0]['T_base_camera'][0][:3] = [0, 0, 0]
            manifest.write_text(json.dumps(x))
            self.assertFalse(run(manifest, p/'bad_pose')['passed'])
            self.assertFalse((p/'bad_pose/candidate.json').exists())

    def test_planar_world_rejected(self):
        from .register_fixed import estimate
        from types import SimpleNamespace
        k = np.array([[510., 0, 325], [0, 510., 240], [0, 0, 1]])
        f = SimpleNamespace(K=k, f=k.diagonal()[:2], c=k[:2, 2], gray=np.zeros((480, 640), 'uint8'))
        xy = np.random.default_rng(25).uniform(-.35, .35, (90, 2))
        pts = np.column_stack([xy, np.ones(len(xy)), xy*f.f + f.c])
        with self.assertRaisesRegex(ValueError, 'near-planar'):
            estimate(dict(enumerate(np.split(pts, 3))), f)

    def test_inverse_model(self):
        xy = np.array([[.41, -.23], [-.42, .12], [.05, .06]])
        d = np.array([.03, -.02, .001, -.001, .002])
        out = undistort(xy, 'inverse_brown_conrady', d)
        self.assertTrue(np.isfinite(out).all())
        self.assertGreater(float(abs(xy-out).max()), 1.e-4)


if __name__ == '__main__':
    import sys
    if len(sys.argv) == 3 and sys.argv[1] == '--fixture':
        folder = Path(sys.argv[2])
        folder.mkdir(parents=True, exist_ok=False)
        manifest, t = scene(folder)
        (folder/'truth_for_test_only.json').write_text(json.dumps(t.tolist()))
        print(manifest)
    else:
        unittest.main()
