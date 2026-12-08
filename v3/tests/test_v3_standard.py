import copy
import json
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from concurrent.futures import ThreadPoolExecutor
import yaml

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from autocollect.config import load,digest
from autocollect.driver import DemoDriver,AgentDriver
from autocollect.engine import Run
from autocollect.planner import make_plan,verify_plan
from autocollect.observations import scoped_regions
from autocollect.worker import Worker,TaskContext


def fixture():
    cfg=load();scene=json.loads((ROOT/'examples/scene.json').read_text())
    u=DemoDriver(SimpleNamespace(cfg=cfg)).call('preflight',{})['usable_view']
    return cfg,scene,u


class RequestAndCoverage(unittest.TestCase):
    def test_small_request_and_legacy_roundtrip(self):
        request=yaml.safe_load((ROOT/'config.example.yaml').read_text())
        request['user']['robot_setup']='dual';request['options']['objects']['images']=301
        request['options']['background']['focus_ratio']=.7
        cfg=load(data=request)
        self.assertEqual(cfg['robot']['setup'],'dual');self.assertEqual(cfg['planning']['objects']['count'],301)
        self.assertAlmostEqual(cfg['planning']['background']['context_ratio'],.3)
        self.assertEqual(load(data=cfg),cfg)
        request['options']['objects']['typo_images']=300
        with self.assertRaises(ValueError):load(data=request)

    def test_profile_overlays_without_overriding_request(self):
        request=yaml.safe_load((ROOT/'config.example.yaml').read_text())
        with tempfile.TemporaryDirectory() as d:
            profile=Path(d)/'robot.yaml';profile.write_text(yaml.safe_dump({'robot':{'control':{'host':'fixture-only'},'joint_speed_rad_s':.2}}))
            request['user']['device_profile']=str(profile)
            cfg=load(data=request)
            self.assertEqual(cfg['robot']['control']['host'],'fixture-only')
            self.assertEqual(cfg['robot']['control']['transport_policy'],'existing_session_only')
            self.assertEqual(cfg['robot']['joint_speed_rad_s'],.2)

    def test_six_objects_have_low_extreme_and_azimuth_coverage(self):
        cfg,scene,u=fixture()
        scene['objects']=[dict(id=f'object_{i}',center_m=[.45+(i%3)*.06,-.09+(i//3)*.18,.045],size_m=[.04,.04,.04]) for i in range(6)]
        previews=[];p=make_plan(cfg,scene,u,'objects',on_progress=previews.append);verify_plan(p,cfg)
        self.assertEqual(len(p['views']),300);self.assertGreater(len(previews),1)
        for row in p['coverage'].values():
            self.assertEqual(row['angle_counts'],{'standard':25,'low_oblique':15,'extreme':10})
            self.assertEqual(len(row['azimuth_sectors']),6)
        bad=copy.deepcopy(p);bad['views'][0]['view_type']='extreme' if bad['views'][0]['view_type']!='extreme' else 'standard'
        bad.pop('plan_hash');bad['plan_hash']=digest(bad)
        with self.assertRaises(ValueError):verify_plan(bad,cfg)

    def test_background_scope_and_clipping(self):
        cfg,scene,u=fixture();bg=cfg['planning']['background'];bg['include']=['work_surface','curtain'];bg['count']=30
        p=make_plan(cfg,scene,u,'background');verify_plan(p,cfg)
        self.assertEqual({v['region']['id'] for v in p['views']},{'work_table','curtain'})
        self.assertEqual(p['background_scope']['not_observed'],[])
        bg['extent']={'frame':'world','min_m':[.4,-.1,0],'max_m':[.6,.1,.1]}
        r=scoped_regions(scene['operation_regions'],bg)[0]
        self.assertAlmostEqual(r['size_m'][0],.2);self.assertAlmostEqual(r['size_m'][1],.2)


class RuntimeBehavior(unittest.TestCase):
    def test_queue_timeout_cancels_task(self):
        cfg,scene,_=fixture();cfg['workflow']['task_queue_max_seconds']=.02
        with tempfile.TemporaryDirectory() as d:
            r=Run(cfg,scene,Path(d)/'run')
            with self.assertRaisesRegex(TimeoutError,'No worker'):AgentDriver(r).call('preflight',{})
            self.assertTrue(r.tasks[0]['cancel_requested']);self.assertEqual(r.tasks[0]['status'],'failed')

    def test_health_is_worker_heartbeat_not_page_polling(self):
        cfg,scene,_=fixture()
        with tempfile.TemporaryDirectory() as d:
            r=Run(cfg,scene,Path(d)/'run');t=r.add_task('capture',{});t['status']='running';t['heartbeat']-=4
            first=r.snapshot();second=r.snapshot()
            self.assertEqual(first['tasks'][0]['health'],'stale')
            self.assertEqual(second['tasks'][0]['health'],'stale')
            t['heartbeat']-=10;self.assertEqual(r.snapshot()['tasks'][0]['health'],'lost')
            self.assertEqual(first['capture_targets'],{'objects':300,'background':300})

    def test_finished_run_clock_does_not_keep_accumulating(self):
        cfg,scene,_=fixture()
        with tempfile.TemporaryDirectory() as d:
            r=Run(cfg,scene,Path(d)/'run');r.set_state('completed')
            a=r.snapshot()['performance']['elapsed_seconds'];time.sleep(.01)
            self.assertEqual(a,r.snapshot()['performance']['elapsed_seconds'])

    def test_worker_serializes_device_but_overlaps_scene(self):
        active=0;maximum=0;guard=threading.Lock();device_started=threading.Event();scene_ran=threading.Event()
        class API:
            def call(self,path,body=None):return {'cancel_requested':False}
        def device(payload,ctx):
            nonlocal active,maximum
            with guard:active+=1;maximum=max(maximum,active)
            device_started.set();self.assertTrue(scene_ran.wait(2))
            with guard:active-=1
            return {'status':'passed'}
        def scene(payload,ctx):
            self.assertTrue(device_started.wait(2));scene_ran.set();return {'status':'passed'}
        worker=Worker(API(),{'handeye':device,'preflight':device,'infer_scene':scene},'fixture')
        with ThreadPoolExecutor(max_workers=3) as pool:
            jobs=[pool.submit(worker.execute,{'task_id':str(i),'kind':kind,'payload':{}}) for i,kind in enumerate(['handeye','preflight','infer_scene'])]
            for j in jobs:j.result(3)
        self.assertEqual(maximum,1);self.assertTrue(scene_ran.is_set())

    def test_bridge_loss_cancels_worker_without_command_retry(self):
        class API:
            def __init__(self):self.calls=0
            def call(self,path,body=None):self.calls+=1;raise OSError('offline')
        api=API();shutdown=threading.Event();ctx=TaskContext(api,{'task_id':'fixture'},shutdown)
        ctx.thread.start();ctx.thread.join(2)
        self.assertTrue(shutdown.is_set());self.assertTrue(ctx.cancelled.is_set());self.assertEqual(api.calls,1)

if __name__=='__main__':unittest.main()
