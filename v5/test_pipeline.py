import json, unittest
from pathlib import Path
import tempfile
import numpy as np
import workflow, gates, capture

class Pipeline(unittest.TestCase):
    def test_three_profiles(self):
        with tempfile.TemporaryDirectory() as root:
            for robot in ('ur5e','franka','yuejiang'):
                d=workflow.dry_run(robot,Path(root)/robot)
                self.assertEqual(set(d),set(workflow.GRAPH))
                self.assertTrue(all(not v['motion_authorized'] for v in d.values()))
    def test_rejected(self):
        with self.assertRaises(ValueError):
            workflow.request({},'perception','objects',{})
        with tempfile.TemporaryDirectory() as root:
            seen=[]
            def handle(req,cancel):
                seen.append(req['tool'])
                return {}
            with self.assertRaises(ValueError):
                workflow.run(dict(run_id='test',robot='franka'),dict.fromkeys(workflow.GRAPH,handle),
                             lambda k,r:k!='coverage',Path(root)/'fail')
            self.assertNotIn('background',seen)
            self.assertEqual(seen.count('objects'),1)
    def test_capture(self):
        with tempfile.TemporaryDirectory() as base:
            img=np.zeros((4,5,3),np.uint8)
            z=np.ones((4,5),np.uint16)
            def frame(sn):return img,z,dict(depth_aligned_to_color=True,serial=sn,units=.001)
            snap=dict(stationary=True,paired=True,arm='wrist',q=[0]*7,unix=1,
                      T_base_ee=np.eye(4).tolist(),wrist=frame('a'),fixed=frame('b'))
            row=capture.commit(base,'objects',4,snap,np.eye(4),{4})
            self.assertEqual(row['role'],'heldout')
            self.assertEqual(len(list(Path(base).glob('objects/004/*.png'))),4)
            with self.assertRaises(FileExistsError):
                capture.commit(base,'objects',4,snap,np.eye(4),{4})
            with self.assertRaises(ValueError):
                capture.commit(base,'lighting',1,snap,np.eye(4),set())
    def test_bounds(self):
        r=dict(objects={'part':dict(passed=False)},passed=False,training_views=10,requests=[{}])
        self.assertEqual(gates.coverage_action(r,False,2),'request_verified_supplement')
        for args in [(False,13),(False,0),(True,2)]:
            self.assertEqual(gates.coverage_action(r,*args),'report_unresolved')
    def test_trial_verdict(self):
        result=json.loads((workflow.ROOT/'results/ur5e.json').read_text())
        self.assertEqual(gates.final(**result['evidence']),result['verdict'])
        self.assertFalse(result['verdict']['passed'])

class CandidateTests(unittest.TestCase):
    def test_six_and_seven_axes(self):
        from adaptive.plan import Bank,Planner
        for dof in [6,7]:
            items=[]
            for x,y in [(i+.5,j+.5) for i,j in np.ndindex(5,3)]+[(-1,1),(6,1),(2,-1),(2,4)]:
                t=np.diag([1.,-1.,-1.,1.])
                t[:3,3]=[x/10,y/10,.4]
                items.append(dict(q=[len(items)*.12]+[0.]*(dof-1),T_base_camera=t.tolist(),feasible=True))
            b=Bank(dict(start=[0]*dof,targets={'part':[.25,.15,.03]},roi=[[0,0],[.5,.3]],
                        usable_xyxy=[-1,-1,1,1],range_m=[.1,.6],table_z_m=0,candidates=items,
                        budget=dict(objects=5,near_per_object=0,background=19,operation_ratio=15/19,max_extra=12)))
            p=Planner(b)
            self.assertEqual(len(p.objects()),5)
            self.assertEqual(len(p.background()),19)
