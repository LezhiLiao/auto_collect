"""Exercise training-only extensions and unchanged split. Synthetic files only."""
import json
import tempfile
from pathlib import Path
import unittest
import numpy as np
from .build_scene import training_stops, record


def fixture(p, n):
    for q in ['objects','supplement','quality']:
        (p/q).mkdir()
    for q in ['objects','supplement']:
        (p/q/'session.json').write_text('{"site":"trial"}')
    (p/'quality/decision_final.json').write_text('{"allow_clear":true}')
    (p/'supplement/done.json').write_text(json.dumps(dict(count=n,parked=True)))
    for i in range(n):
        q=p/'supplement'/f'{i:03d}'
        q.mkdir()
        camera=dict(color='wrist.png', depth='wrist_z.png', T_base_camera=np.eye(4).tolist())
        (q/'sample.json').write_text(json.dumps(dict(id=i,role='train',supplement=True,phase='objects',wrist=camera)))
        (q/'wrist.png').touch()
        (q/'wrist_z.png').touch()


class ExtraStops(unittest.TestCase):
    def test_extension(self):
        with tempfile.TemporaryDirectory(dir='/dev/shm') as tmp:
            p=Path(tmp)
            before=training_stops(p,'objects')
            fixture(p,12)
            self.assertEqual(training_stops(p,'objects'),before+list(range(75,87)))
            self.assertEqual(len(training_stops(p,'background')),135)
            self.assertEqual(record(p,'objects',86,'wrist')['id'],'086')
            f=p/'supplement/011/sample.json'
            f.write_text(f.read_text().replace('train','heldout'))
            with self.assertRaises(ValueError):
                record(p,'objects',86,'wrist')
            (p/'supplement/session.json').write_text('{"site":"different"}')
            with self.assertRaises(ValueError):
                training_stops(p,'objects')

    def test_limits(self):
        with tempfile.TemporaryDirectory(dir='/dev/shm') as tmp:
            p=Path(tmp)
            fixture(p,13)
            with self.assertRaises(ValueError):
                training_stops(p,'objects')
