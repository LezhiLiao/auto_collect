import copy,json,sys,tempfile,threading,time,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from autocollect.config import load,allocate,digest
from autocollect.driver import DemoDriver
from autocollect.planner import make_plan,verify_plan,DemoAdapter
from autocollect.engine import Run
from autocollect.verifier import resume_allowed,ProgressGuard,classify
from types import SimpleNamespace

def fixture():
    cfg=load(ROOT/'config.example.yaml');scene=json.loads((ROOT/'examples/scene.json').read_text());u=DemoDriver(SimpleNamespace(cfg=cfg)).call('preflight',{})['usable_view'];return cfg,scene,u

class Planning(unittest.TestCase):
    def test_config_and_exact_quota(self):
        cfg,_,_=fixture();self.assertEqual(allocate(301,[.6,.4]),[181,120]);self.assertEqual(cfg['planning']['objects']['layers_m'],[.05,.15,.25])
        for key,value in [('operation_ratio',.7),('context_ratio',0.)]:
            bad=copy.deepcopy(cfg);bad['planning']['background'][key]=value
            with self.assertRaises(ValueError):load(data=bad)
        cfg['robot']['joint_speed_rad_s']=.8
        with self.assertRaises(ValueError):load(data=cfg)
    def test_object_clearance_and_independent_tamper_detection(self):
        cfg,scene,u=fixture();cfg['planning']['objects']['count']=9;p=make_plan(cfg,scene,u,'objects');r=verify_plan(p,cfg);self.assertEqual(r['status'],'passed')
        for v in p['views']:self.assertLess(abs(v['actual_gripper_gap_m']-v['layer_m']),cfg['planning']['height_tolerance_m'])
        self.assertEqual({v['layer_m'] for v in p['views']},{.05,.15,.25})
        bad=copy.deepcopy(p);bad['commands'][0]['target_q'][0]+=.1
        with self.assertRaises(ValueError):verify_plan(bad,cfg)
        bad=copy.deepcopy(p);bad.pop('plan_hash');bad['views'][0]['T_base_camera'][2][3]+=.01;bad['plan_hash']=digest(bad)
        with self.assertRaises(ValueError):verify_plan(bad,cfg)
    def test_background_quota_view_types_and_regions(self):
        cfg,scene,u=fixture();scene['phase']='background';scene['objects']=[];p=make_plan(cfg,scene,u,'background');verify_plan(p,cfg)
        self.assertEqual(sum(v['group']=='operation' for v in p['views']),180);self.assertEqual(sum(v['group']=='context' for v in p['views']),120)
        self.assertEqual({v['view_type'] for v in p['views']},{'high_global','low_detail','extreme'});self.assertTrue(any(v['direction_only'] for v in p['views']))
    def test_deadline(self):
        cfg,scene,u=fixture()
        with self.assertRaises(TimeoutError):make_plan(cfg,scene,u,'objects',time.monotonic()-1)
    def test_resume_physical_evidence_and_stall(self):
        cfg,_,_=fixture();self.assertTrue(classify('possible cable taut / reflex',cfg)['physical_attention_required']);e={k:True for k in ['prefix_audited','fresh_robot_idle','recovery_path_verified','dependencies_match','physical_issue_cleared']};e['plan_hash']='a'
        self.assertTrue(resume_allowed(e,'a',0));self.assertFalse(resume_allowed(e,'a',1));self.assertFalse(resume_allowed(e,'b',0));g=ProgressGuard(cfg);g.last_heartbeat-=20;self.assertIn('heartbeat',g.check())
    def test_full_pipeline_and_overlap(self):
        cfg,scene,_=fixture();cfg['planning']['objects']['count']=9;cfg['planning']['background']['count']=30
        with tempfile.TemporaryDirectory() as d:
            run=Run(cfg,scene,Path(d)/'run');run.start();deadline=time.monotonic()+60
            while run.state not in ('completed','failed','interrupted') and time.monotonic()<deadline:
                for q in list(run.questions):
                    if q['answer'] is None:run.answer(q['id'],'approve' if q['kind']=='plan_review' else 'cleared',q['plan_hash'])
                time.sleep(.02)
            run.thread.join(5)
            self.assertFalse(run.thread.is_alive())
            self.assertEqual(run.state,'completed',run.events[-3:]);self.assertEqual(run.progress,{'objects':9,'background':30});events=run.events
            object_planning=next(e['seq'] for e in events if e['kind']=='planning_started' and e['data']['phase']=='objects');last_handeye=max(e['seq'] for e in events if e['kind']=='handeye_progress');self.assertLess(object_planning,last_handeye)
            bg_planning=next(e['seq'] for e in events if e['kind']=='planning_started' and e['data']['phase']=='background');last_object=max(e['seq'] for e in events if e['kind']=='capture_progress' and e['data']['phase']=='objects');self.assertLess(bg_planning,last_object)
            self.assertEqual(run.reports['background_dataset']['status'],'passed')
            for phase in ['objects','background']:self.assertTrue((run.directory/phase/'audit.json').exists())
    def test_review_hash_binding(self):
        cfg,scene,_=fixture()
        with tempfile.TemporaryDirectory() as d:
            r=Run(cfg,scene,Path(d)/'run');r.questions=[{'id':'q','answer':None,'kind':'plan_review','plan_hash':'a'}]
            with self.assertRaises(ValueError):r.answer('q','approve','b')
if __name__=='__main__':unittest.main()

class FinalRepair(unittest.TestCase):
    def test_thin_collision_is_locally_repaired_without_rechecking_good_edges(self):
        from unittest.mock import patch
        import numpy as np
        import autocollect.planner as module
        cfg,scene,u=fixture();cfg['planning']['objects']['count']=6;p=make_plan(cfg,scene,u,'objects')
        c=p['commands'][0];center=(np.array(c['start_q'])+c['target_q'])/2
        class Thin(DemoAdapter):
            def __init__(self):self.calls=0
            def check(self,q,scene,clearance):
                self.calls+=1
                if np.linalg.norm(q-center)<.008:return False,'thin_intermediate_obstacle'
                return super().check(q,scene,clearance)
        a=Thin();cache={}
        with self.assertRaises(module.PathVerificationError) as failed:verify_plan(p,cfg,adapter=a,_cache=cache)
        initial_calls=a.calls;self.assertTrue(cache)
        with patch.object(module,'adapter_for',return_value=a):module.repair_final_connections(p,cfg,failed.exception.errors,time.monotonic()+20)
        a.calls=0;report=verify_plan(p,cfg,adapter=a,_cache=cache)
        self.assertEqual(report['status'],'passed');self.assertLess(a.calls,initial_calls);self.assertTrue(p['repairs'][-1]['unchanged_edges_reused'])
