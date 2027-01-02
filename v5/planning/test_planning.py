"""Run with python -B -m unittest planning.test_planning from v4."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from . import run, draft, verify, coarse_samples


def row(i, arm='wrist', dof=6):
    T = np.eye(4)
    T[0, 3] = i*.01
    return dict(stop=i, arm=arm, frame=f'{arm}:{i}', role='train',
                T_base_camera=T.tolist(), q=[i*.02]*dof, sync_id=i, target='obj')


class OfflinePlannerTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir='/dev/shm')
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name)
        self.scene = {'object_ids': ['obj'], 'views': [
            {'image': 'test', 'objects': [{'id': 'obj', 'box': [4, 5, 8, 9]}]}]}

    def plan(self, rows, n, robot='ur5e', phase='objects', **kw):
        cfg = {'planning': {phase: {'count': n}, **kw}}
        return run(robot, phase, rows, self.scene, cfg, self.out)

    def test_proportional_budget_disjoint_arms(self):
        rows = [row(i, 'left') for i in range(10)] + [row(i, 'right') for i in range(6)]
        p = self.plan(rows, 8, 'yuejiang', method='uniform')
        self.assertEqual(p['per_arm'], {'left': 5, 'right': 3})
        self.assertEqual(p['pool_indices'], [0, 2, 4, 7, 9, 10, 12, 15])
        self.assertLess(p['sync_groups'], len(p['views']))
        self.assertTrue(verify(p)['passed'])
        self.assertFalse(p['hardware_executable'])
        self.assertEqual(json.loads(Path(p['path']).read_text()), p)
        self.assertTrue(np.all(abs(np.diff(list(coarse_samples(p, 'left', .02)), axis=0)) <= .020001))
        p['trajectories']['left']['edges'][1]['end'] = 10
        self.assertFalse(verify(p)['passed'])

    def test_known_visibility_and_unknowns(self):
        q = [dict(row(0), visible={'obj': True}), dict(row(1), visible=[]), row(2)]
        p = self.plan(q, 3)
        self.assertTrue(verify(p)['passed'])
        self.assertEqual(p['known_visibility'], 2)
        self.assertEqual(p['target_counts'], {'obj': 1})
        self.assertEqual(p['intended_target_counts'], {'obj': 3})
        p = self.plan(q, 3, objects={'count': 3, 'min_visible': 2})
        self.assertFalse(verify(p)['passed'])

    def test_role_filter_and_source_indices(self):
        pool = [dict(row(0), role='development'), row(1), dict(row(2), role='heldout'),
                dict(row(3), phase='background'), dict(row(4), role=None), row(5)]
        self.assertEqual(self.plan(pool, 2)['pool_indices'], [1, 5])
        self.assertFalse(verify(self.plan(pool, 3))['passed'])
        self.assertFalse(verify(self.plan([], 1))['passed'])
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            self.plan([row(1), row(1)], 1)

    def test_reject_corrupt_pose_limits_gaps_and_missing_joint(self):
        bad = row(1)
        bad['T_base_camera'][0][0] = -1
        self.assertFalse(verify(self.plan([bad], 1))['passed'])
        limits = {'wrist': {'lower': [-.01]*6, 'upper': [.01]*6}}
        self.assertFalse(verify(self.plan([row(1)], 1, joint_limits=limits))['passed'])
        self.assertFalse(verify(self.plan([row(0), row(2)], 2, max_camera_gap_m=.01))['passed'])
        self.assertFalse(verify(self.plan([row(0), row(2)], 2, max_joint_gap_rad=.01))['passed'])
        self.assertFalse(verify(self.plan([dict(row(3), q=None)], 1, require_joints=True))['passed'])
        self.assertFalse(verify(self.plan([row(3)], 1, 'franka'))['passed'])
        self.assertTrue(verify(self.plan([row(3, dof=7)], 1, 'franka'))['passed'])

    def test_draft_and_binding(self):
        d = draft('ur5e', 'objects', self.scene, {})
        self.assertEqual(d['regions'][0]['objects'][0]['box'], [4, 5, 8, 9])
        p = run('ur5e', 'objects', [row(i) for i in range(100)], self.scene, {}, self.out)
        self.assertEqual(d, p['draft'])
        self.assertTrue(verify(p)['passed'])
        p['views'][0]['stop'] = 'other'
        self.assertFalse(verify(p)['passed'])
        self.assertEqual(draft('ur5e', 'background', self.scene, {})['targets'], [])

    def test_archives_if_installed(self):
        root = Path(__file__).resolve().parents[1]
        if not all((root/'data'/f'{r}.json').exists() for r in ('ur5e','franka','yuejiang')):
            self.skipTest('archive metadata unavailable')
        for robot in ('ur5e','franka','yuejiang'):
            pool = json.loads((root/'data'/f'{robot}.json').read_text())
            for phase, n in [('objects', 75), ('background', 150)]:
                rows = pool[phase]
                p = self.plan(rows, n, robot, phase, require_joints=True)
                report = verify(p)
                self.assertTrue(report['passed'], report)
                self.assertTrue(all(rows[i]['role'] == 'train' for i in p['pool_indices']))
                self.assertEqual(len(p['pool_indices']), n)
                if robot == 'ur5e':
                    archive = Path.home()/'Project/latex/autorsr_agent/资料/aicode/view_ablation/ur5e_75_100/c75_150_train.json'
                    if archive.exists():
                        self.assertEqual([v['stop'] for v in p['views']], json.loads(archive.read_text())[phase])
