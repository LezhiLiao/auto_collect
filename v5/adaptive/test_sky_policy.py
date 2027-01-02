"""Offline contracts for the shared selector and independent multi-lamp fitting."""
import unittest
import numpy as np
from adaptive.sky_policy import settings,decide,manifest,world_points,footprint
from adaptive.sky_lines import match,refine
from scipy.spatial.transform import Rotation

cam=dict(fx=330,fy=330,cx=320,cy=180,width=640,height=360,lens='pinhole')
def pose_bank(n):
    poses=[]
    for a in np.arange(n)*2*np.pi/n:
        T=np.eye(4)
        T[:3,:3]=Rotation.from_euler('ZY',[a,1.1]).as_matrix()
        T[:3,3]=[.32*np.cos(a),.32*np.sin(a),.32]
        poses.append(T)
    return poses

class TestShared(unittest.TestCase):
    def test_profile(self):
        cfg=settings()
        self.assertEqual(cfg['exposure_prior_us'],32)
        self.assertIn(32,cfg['exposures_us'])
        self.assertFalse(cfg['use_for_reconstruction'])
        self.assertEqual(cfg['max_sampling_passes'],1)
    def test_different_mounts(self):
        bank=pose_bank(9)
        d=dict(cameras={'w':cam},workspace_center_m=[0,0,0],plane_height_above_center_m=2.36,
               candidates=[dict(camera='w',id=i,feasible=True,T_world_camera=x) for i,x in enumerate(bank)])
        a=manifest(d)
        self.assertEqual(a,manifest(d))
        self.assertFalse(a['motion_authorized'])
        d['cameras']['w']=dict(cam,fx=750,fy=750)
        b=manifest(d)
        self.assertLess(b['fine_counts'][0],a['fine_counts'][0])
        d['candidates'][0]['feasible']=False
        with self.assertRaises(ValueError):manifest(d)
    def test_blocked(self):
        cfg=dict(settings()['selection'],directions=100,fine_directions=300,max_candidate_checks=2)
        items=pose_bank(6)
        for c in [dict(cam,body_mask=np.ones((272,272))),dict(cam,mask_rectangles_px=[[0,0,640,360]])]:
            self.assertEqual(decide(items,c,[0,0,0],2.,conf=cfg)['status'],'no_usable_views')
        r=decide(items,cam,[0,0,0],2.,conf=cfg,admissible=lambda i:False)
        self.assertEqual(r['checked'],2)
        self.assertEqual(r['indices'],[])
    def test_three_strips(self):
        rows=[]
        for lamp in [-1.52,-.69,.48]:
            for i,x in enumerate([-.31,-.15,.03,.29,.42]):
                o=np.array([x,.05*i,.24])
                points=np.array([[lamp+d,y,2.5] for y in np.linspace(-1,1,220) for d in np.linspace(-.025,.025,11)])
                r=(points-o)/2.26
                n=np.array([1,0,(x-lamp)/2.26]);n=n/np.linalg.norm(n)
                ends=(np.array([[lamp,-1,2.5],[lamp,1,2.5]])-o)/2.26
                rows.append(dict(normal=n,o=o,id=i,ends=ends,w=cam,r=r,n=n[:2],b=-n[2],xy=r[:,:2]*330,rgb=[123,94,102]))
        groups=match(rows)
        self.assertEqual(len(groups),3)
        fits=sorted([refine([rows[i] for i in g]) for g in groups],key=lambda f:f['center_m'][0])
        for x,f in zip([-1.52,-.69,.48],fits):
            np.testing.assert_allclose(f['center_m'],[x,0,2.5],atol=.002)
            self.assertAlmostEqual(f['width_m'],.05,places=3)
