"""Run from v4 via python -B -m unittest calibration.test_calibration."""
from contextlib import contextmanager
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np

from . import run, verify
from .acquisition import collect_pairs


def pose(x, y, z, a, b):
    c, s, u, v = np.cos(a), np.sin(a), np.cos(b), np.sin(b)
    return np.array([[u, 0, v, x], [s*v, c, -s*u, y],
                     [-c*v, s, c*u, z], [0., 0., 0., 1.]])


X = pose(.045, .07, -.12, .12, -.42)
Y = pose(.3, -.1, .7, -.2, .34)


def samples(target=Y, single_axis=False):
    rows = []
    for i in range(12):
        b = pose(.12+.003*i, -.03, .15, i*.02, 0. if single_axis else .18*np.cos(i))
        c = np.linalg.inv(b @ X) @ target
        rows.append(dict(id=str(i), T_base_ee=b.tolist(), T_cam_target=c.tolist()))
    return dict(pairs=rows)


class CalibrationTest(TestCase):
    def solve(self, arms, robot='ur5e', cfg=None, **extra):
        with TemporaryDirectory(dir='/dev/shm') as temp:
            result = run(robot, dict(arms=arms, **extra), cfg or {}, temp)
        return result, verify(result)

    def test_solve(self):
        for robot in ['franka', 'ur5e']:
            result, verdict = self.solve(dict(wrist=samples()), robot)
            self.assertTrue(verdict['passed'], verdict)
            arm = result['arms']['wrist']
            np.testing.assert_allclose(arm['T_ee_camera'], X, atol=1e-10)
            self.assertEqual(arm['holdout_ids'], ['9', '10', '11'])

    def test_dual(self):
        rel = pose(.1, 1., -.1, .15, -.03)
        arms = dict(left=samples(np.linalg.inv(rel) @ Y), right=samples())
        result, verdict = self.solve(arms, 'yuejiang', shared_static_target=True)
        self.assertTrue(verdict['passed'], verdict)
        np.testing.assert_allclose(result['registration']['T_right_base_left_base'], rel, atol=1e-10)
        self.assertFalse(self.solve(arms, 'yuejiang')[1]['passed'])
        self.assertFalse(self.solve(arms, 'yuejiang', shared_static_target=True,
                                    T_right_base_left_base=np.eye(4))[1]['replay_usable'])

    def test_independent_error(self):
        item = samples()
        item['pairs'][-1]['T_cam_target'][0][3] += .02
        result, verdict = self.solve(dict(wrist=item))
        self.assertFalse(verdict['replay_usable'])
        np.testing.assert_allclose(result['arms']['wrist']['T_ee_camera'], X, atol=1e-10)
        self.assertAlmostEqual(result['arms']['wrist']['holdout_max_translation_m'], .02)

    def test_reuse(self):
        item = dict(T_ee_camera=X.tolist(), pairs=[])
        result, verdict = self.solve(dict(wrist=item))
        self.assertTrue(verdict['replay_usable'])
        self.assertFalse(verdict['passed'])
        self.assertEqual(result['arms']['wrist']['status'], 'unverified')
        item.update(samples())
        for i, p in enumerate(item['pairs']):
            p['role'] = 'train' if i < 9 else 'validation'
        self.assertFalse(self.solve(dict(wrist=item), cfg={'policy': 'reuse'})[1]['passed'])
        item.update(independent_holdout=True)
        self.assertTrue(self.solve(dict(wrist=item), cfg={'policy': 'reuse'})[1]['passed'])

    def test_bad_input(self):
        corrupt = samples()
        corrupt['pairs'][-1]['id'] = '0'
        for item in [{}, samples(single_axis=True), corrupt, dict(T_ee_camera=np.ones((4, 4)))]:
            verdict = self.solve(dict(wrist=item))[1]
            self.assertFalse(verdict['passed'])
            self.assertFalse(verdict['replay_usable'])
        self.assertFalse(self.solve(dict(right=samples()), 'yuejiang')[1]['replay_usable'])


class FakeDevice:
    verified = True
    cancelled = False
    count = profile_max_samples = 12
    calls = 0
    fail_at = None

    @contextmanager
    def open_verified_handeye(self, *args):
        yield self

    def move_and_capture(self, i, deadline):
        self.calls += 1
        if i == self.fail_at:
            return dict(status='unknown')
        p = samples()['pairs'][i]
        p.update(image_ref=f'synthetic/{i}', synchronized=True)
        return dict(status='settled_and_captured', pairs={'wrist': p})


class CaptureTest(TestCase):
    def test_capture(self):
        device = FakeDevice()
        data = collect_pairs(device, object(), ['wrist'])
        self.assertEqual(len(data['arms']['wrist']['pairs']), 12)

    def test_no_retry(self):
        device = FakeDevice()
        device.fail_at = 2
        with self.assertRaises(RuntimeError):
            collect_pairs(device, object(), ['wrist'])
        self.assertEqual(device.calls, 3)
        device.verified = False
        with self.assertRaises(ValueError):
            collect_pairs(device, object(), ['wrist'])
        self.assertEqual(device.calls, 3)


class BridgeTest(TestCase):
    def setUp(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from .acquisition import collect_v3

        self.pre = dict(camera_test_passed=True, exposure_locked=True, geometry_verified=True)
        self.run_state = SimpleNamespace(cfg={'mode': 'real'}, stop_requested=False, stop=Mock())
        self.driver = SimpleNamespace(call=Mock(), run=self.run_state)
        self.collect = lambda **kw: collect_v3(self.driver, self.pre, {}, **kw)

    def test_v3_worker(self):
        data = collect_pairs(FakeDevice(), object(), ['wrist'])
        view = dict(established_during='handeye', serial='TEST', stream='test', mount_hash='test',
                    intrinsics={'width': 8}, allowed_rect_xyxy=[0, 0, 8, 8], calibration_hash='test')
        self.driver.call.return_value = dict(status='passed', calibration=data, usable_view=view)
        self.assertEqual(self.collect()['arms'], data['arms'])
        self.assertEqual(self.driver.call.call_count, 1)
        self.assertEqual(self.driver.call.call_args[0][0], 'handeye')
        self.run_state.stop.assert_not_called()

    def test_v3_no_evidence(self):
        self.driver.call.return_value = dict(status='passed')
        with self.assertRaises(ValueError):
            self.collect()
        self.run_state.stop_requested = True
        with self.assertRaises(ValueError):
            self.collect()
        self.assertEqual(self.driver.call.call_count, 1)

    def test_v3_deadline(self):
        from threading import Event
        stopped = Event()
        self.run_state.stop.side_effect = stopped.set

        def wait_for_cancel(*args):
            self.assertTrue(stopped.wait(1))
            raise InterruptedError('worker interrupted')

        self.driver.call.side_effect = wait_for_cancel
        with self.assertRaises(TimeoutError):
            self.collect(timeout_s=.01)
        self.assertEqual(self.driver.call.call_count, 1)
        self.run_state.stop.assert_called_once()
