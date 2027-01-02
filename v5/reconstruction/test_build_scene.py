"""Synthetic sensor file layout, mask derivation, registration and training export."""
from pathlib import Path
import json
import tempfile
import shutil
import unittest
from unittest.mock import patch
from .test_register_fixed import scene
from . import build_scene as b


def synthetic(base, corrupt=False):
    base.mkdir(exist_ok=True)
    manifest, _ = scene(base, runtime=True)
    raw = b.read(manifest)
    ids = [i for i in range(13) if i != 4]
    for i,a in zip(ids, raw['wrist']):
        folder = base/'objects'/f'{i:03d}'
        folder.mkdir(parents=True)
        row = {}
        for cam,d in [('wrist',a),('fixed',raw['fixed'])]:
            row[cam] = dict(d,color=cam+'.png',depth=cam+'_z.png')
            for k in ('color','depth'):
                shutil.copyfile(base/d[k],folder/row[cam][k])
        if corrupt:
            z = b.load(folder/'fixed_z.png')
            b.write(folder/'fixed_z.png',z+100)
        (folder/'sample.json').write_text(json.dumps(row))
    out=base/'fresh'
    out.mkdir()
    with patch.dict(b.COUNTS,objects=13), patch.dict(b.TEST,objects=(4,)):
        return b.prepare(base,'objects',out)


class TestDataset(unittest.TestCase):
    def test_excluded_stop_not_read(self):
        with tempfile.TemporaryDirectory(dir='/dev/shm') as tmp:
            p = Path(tmp)
            r = synthetic(p)
            self.assertNotIn(4, r['train_stops'])
            self.assertTrue(r['fixed_used'], r)
            self.assertEqual(r['train_views'],13)
            self.assertGreater(r['independent_voxels'],250)
            self.assertEqual(b.read(p/'fresh/dataset/split.json')['test'], [])
            self.assertFalse((p/'objects/004').exists())

    def test_no_failed_fixed(self):
        with tempfile.TemporaryDirectory(dir='/dev/shm') as tmp:
            p = Path(tmp)
            r = synthetic(p,True)
            self.assertFalse(r['fixed_used'])
            self.assertEqual(r['train_views'],12)
            self.assertFalse(any(f.startswith('fixed') for f in b.read(p/'fresh/dataset/split.json')['train']))

    def test_locked_split(self):
        self.assertEqual(list(b.TEST['objects']),[4,13,22,31,40,49,58,67])
        self.assertEqual(list(b.TEST['background']),list(range(4,145,10)))
