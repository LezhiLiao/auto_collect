"""Synthetic pinhole observations with a separate, poisoned holdout."""
from unittest import TestCase, skipUnless
import numpy as np
from .test_calibration import X, samples
try:
    from .reprojection import refine
except ImportError as exc:
    refine = None
    scipy_error = str(exc)
else:
    scipy_error = ''


@skipUnless(refine, 'Optional SciPy optimizer unavailable: ' + scipy_error)
class ReprojectionTest(TestCase):
    def setUp(self):
        self.pairs = samples()['pairs']
        self.frames = {}
        xyz = np.array([[i*.01, j*.01, 0.] for i in range(5) for j in range(4)])
        for i, pair in enumerate(self.pairs):
            pair['role'] = 'train' if i < 9 else 'validation'
            c = np.array(pair['T_cam_target'])
            camera = xyz @ c[:3, :3].T + c[:3, 3]
            self.frames[pair['id']] = dict(object_points_m=xyz, uv_normalized=camera[:, :2]/camera[:, 2:],
                                            fx=600., fy=600.)
            pair['T_cam_target'][0][3] += .0003*np.cos(i)

    def test_recover(self):
        result = refine(self.pairs, self.frames)
        np.testing.assert_allclose(result['T_ee_camera'], X, atol=1e-8)
        self.assertLess(result['joint']['validation']['rms_px'], 1e-6)
        self.frames['11']['uv_normalized'] += .03
        self.pairs[-1]['T_cam_target'][0][3] += .01
        changed = refine(self.pairs, self.frames)
        self.assertGreater(changed['joint']['validation']['rms_px'], 1.)
        np.testing.assert_allclose(result['T_ee_camera'], changed['T_ee_camera'], atol=1e-12)

    def test_missing_role(self):
        del self.pairs[0]['role']
        with self.assertRaises(ValueError):
            refine(self.pairs, self.frames)

    def test_stage_validation(self):
        from tempfile import TemporaryDirectory
        from . import run, run_with_corners, verify
        rows = [dict(self.frames[p['id']], id=p['id'], role=p['role']) for p in self.pairs]
        item = dict(pairs=self.pairs, corners=dict(pairs=rows))
        data = dict(arms=dict(left=item, right=item), shared_static_target=True)
        cfg = dict(max_frame_rms_px=1.)
        with TemporaryDirectory(dir='/dev/shm') as tmp:
            baseline = run('yuejiang', data, cfg, tmp)
            self.assertNotIn('reprojection', baseline['arms']['left'])
            report = run_with_corners('yuejiang', data, cfg, tmp)
            self.assertTrue(verify(report)['passed'])
            self.assertEqual(report['registration']['status'], 'verified')
            report['registration']['T_right_base_left_base'][0][3] += .02
            self.assertFalse(verify(report)['passed'])
            report['registration']['T_right_base_left_base'][0][3] -= .02
            report['arms']['left']['T_ee_camera'][0][3] += .02
            self.assertFalse(verify(report)['passed'])
            self.frames['11']['uv_normalized'] += .03
            report = run_with_corners('yuejiang', data, cfg, tmp)
            self.assertFalse(verify(report)['passed'])
            self.assertIn('validation reprojection outside tolerance', report['arms']['left']['reasons'])
            del item['corners']
            no_corners = run_with_corners('yuejiang', data, cfg, tmp)
            self.assertEqual(baseline['arms'], no_corners['arms'])
