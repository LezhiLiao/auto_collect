"""Offline only. No adapter from a robot installation is loaded."""
from importlib.util import find_spec
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import plan_registered


def demo_inputs():
    cfg = dict(version=3, mode='demo',
        robot=dict(control=dict(mode='provided_controller', transport_policy='existing_session_only'),
                   joint_speed_rad_s=.7, acceleration_rad_s2=1., jerk_rad_s3=10.),
        planning=dict(max_seconds=60, target_seconds=30, position_tolerance_m=.01,
                      orientation_tolerance_deg=8, height_tolerance_m=.01, min_scaled_sigma=.03,
                      lateral_flexibility_m=.03, dense_step_rad=.004, clearance_m=.04,
                      max_ik_seeds=2, local_repair_attempts=0,
                      objects=dict(count=75, height_reference='gripper_collision_lowest_z_minus_object_top_z',
                                   layers_m=[.05,.15,.25], layer_weights=[1,1,1], azimuth_span_deg=300),
                      background=dict(count=150, operation_ratio=.6, context_ratio=.4,
                          view_types=dict(high_global=.30, low_detail=.45, extreme=.25),
                          height_m=dict(high_global=.65, low_detail=.25, extreme=.40),
                          tilt_from_vertical_deg=dict(high_global=15, low_detail=35, extreme=70),
                          min_known_region_views=1)),
        camera=dict(exposure_us=10000, gain=16, white_balance_k=4600, max_white_clip_fraction=.01,
                    max_channel_clip_fraction=.05, min_depth_fraction=.4),
        verifier=dict(heartbeat_seconds=10, stalled_seconds=30, max_checked_resume_attempts=0))
    scene = dict(units='m', frame='robot_base', registered=True, table=dict(z_m=.02), keepouts=[],
                 objects=[dict(id='item', center_m=[.5,0,.045], size_m=[.06,.06,.05])],
                 operation_regions=[dict(id='tray',center_m=[.5,0,.02],size_m=[.35,.35,.01])],
                 context_regions=[dict(id='desk',center_m=[.55,.1,.02],size_m=[.2,.2,.01])])
    usable = dict(intrinsics=dict(width=640, height=360, fx=230, fy=230, ppx=320, ppy=180),
                  allowed_rect_xyxy=[5,5,635,355], exclusion_polygons_px=[], margin_px=4)
    controller = dict(source='synthetic', robot='ur5e', arm='wrist', frame='robot_base', q=[.5,0,.6,0,0,0])
    return scene, usable, cfg, controller


@unittest.skipUnless(find_spec('autocollect'), 'registered tests require PYTHONPATH=../v3')
class RegisteredTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir='/dev/shm')
        self.addCleanup(tmp.cleanup)
        self.out = tmp.name
        self.args = demo_inputs()

    def test_two_phases_one_verification_each(self):
        from autocollect import planner
        with patch.object(planner, 'verify_plan', wraps=planner.verify_plan) as check:
            for phase, count in [('objects', 6), ('background', 10)]:
                if phase == 'background':
                    self.args[0]['objects'] = []
                result = plan_registered('ur5e', phase, *self.args, self.out, count=count)
                self.assertEqual(result['count'], count)
                self.assertTrue(result['verification']['independent'])
                self.assertFalse(result['hardware_executable'])
                self.assertEqual(result['mode'], 'demo')
            self.assertEqual(check.call_count, 2)

    def test_obstacle_aborts_no_repair(self):
        self.args[0]['keepouts'].append(dict(id='wall',min_m=[-1,-1,-1],max_m=[1,1,1]))
        with self.assertRaisesRegex(ValueError, 'Connection failed'):
            plan_registered('ur5e', 'objects', *self.args, self.out, count=3)

    def test_reject_replay_unregistered_and_stale_start(self):
        self.args[3]['source'] = 'offline_training_pool'
        with self.assertRaisesRegex(ValueError,'provenance'):
            plan_registered('ur5e','objects', *self.args, self.out, count=3)
        self.args[3].update(source='synthetic', q=[0]*6)
        with self.assertRaisesRegex(ValueError,'adapter start'):
            plan_registered('ur5e','objects', *self.args, self.out, count=3)
        self.args[0]['registered'] = False
        with self.assertRaisesRegex(ValueError,'registered metric'):
            plan_registered('ur5e','objects', *self.args, self.out, count=3)

    def test_parked_arm_required(self):
        self.args[3].update(robot='yuejiang', arm='right')
        with self.assertRaisesRegex(ValueError,'parked arm'):
            plan_registered('yuejiang','objects', *self.args, self.out, arm='right', count=3)
