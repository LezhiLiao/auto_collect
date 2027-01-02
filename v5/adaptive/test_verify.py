"""Run as python -B -m unittest adaptive.test_verify from v5."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2 as cv
import numpy as np

from adaptive.verify import gaps, summarize, verify


class TestCoverage(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir='/dev/shm')
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.geo = self.dir/'layout.json'
        self.geo.write_text(json.dumps({'work_surface':{'approx_z_m':0},
            'objects':{'green_cube':dict(estimated_center_m=[0,0,.025],width_m=.05)}}))

    def sample(self,folder,idx=0,depth=350,green=True):
        dest = folder/f'{idx:03d}'
        dest.mkdir(parents=True)
        T = np.diag([1.,-1.,-1.,1.])
        T[2,3]=.375
        meta = dict(id=idx,phase='objects',role='train',wrist=dict(serial='test',frame=idx,
            time_ms=idx,T_base_camera=T.tolist(),color='c.png',depth='d.png',units=.001,
            fx=500.,fy=500.,cx=160.,cy=120.,dist=[0.]*5))
        (dest/'sample.json').write_text(json.dumps(meta))
        img = np.zeros((240,320,3),np.uint8)
        img[84:156,124:196,1 if green else 2] = 200
        self.assertTrue(cv.imwrite(str(dest/'c.png'),img))
        self.assertTrue(cv.imwrite(str(dest/'d.png'),np.full(img.shape[:2],depth,np.uint16)))

    def test_manifest_exclusion_and_append(self):
        first,second = self.dir/'base',self.dir/'additional'
        self.sample(first)
        self.sample(second,idx=1)
        (first/'session.json').write_text('{"heldout":[3]}')
        (first/'003').mkdir()
        (first/'003/sample.json').write_text('this reserved sample must never be read')
        (first/'004').mkdir()
        (first/'004/sample.json').write_text('{"role":"heldout"}')
        probe={}
        r = verify([first,second,second],self.geo,probe)
        self.assertEqual((r['training_views'],r['excluded'],r['duplicates']),(2,2,1))
        self.assertEqual(r['objects']['green_cube']['usable_views'],2)
        self.assertFalse(r['passed'])
        self.assertGreater(probe['green_cube']['stable_stride3_px'],0)
        self.assertTrue(all(req['target']=='green_cube' for req in r['requests']))

    def test_center_inside_but_invalid_observations(self):
        self.sample(self.dir,depth=0)
        self.sample(self.dir,idx=1,depth=160)
        self.sample(self.dir,idx=2,green=False)
        o = verify(self.dir,self.geo)['objects']['green_cube']
        self.assertEqual(o['projected_views'],3)
        self.assertEqual(o['seen_color_views'],2)
        self.assertEqual(o['usable_views'],0)
        self.assertGreater(o['rows'][1]['occluded_fraction'],.9)

    def test_circular_gap(self):
        self.assertEqual(gaps([-179,179])[0],(358.,0.))
        self.assertEqual(gaps([])[0][0],360.)

    def test_repeat_is_not_angular_coverage(self):
        row = dict(source='sim',usable=True,seen=True,close=True,distance_m=.35,
                   azimuth_deg=-175,elevation_deg=50,in_frame=1,
                   color_px=5200,effective_px=5000,valid_fraction=.96)
        obj,requests = summarize('green_cube',[row]*80)
        self.assertFalse(obj['passed'])
        self.assertIn('azimuth_gap',requests[0]['reason'])
        self.assertEqual(requests[0]['azimuth_deg'],5)
        varied = [dict(row,azimuth_deg=i*45-180,elevation_deg=40+3*i) for i in range(8)]
        self.assertTrue(summarize('green_cube',varied)[0]['passed'])
        far = [dict(r,close=False,distance_m=.55) for r in varied]
        self.assertEqual(summarize('green_cube',far)[0]['reasons'],['missing_closeup'])


if __name__=='__main__':
    unittest.main()
