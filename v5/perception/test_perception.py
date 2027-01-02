"""CPU-only contract tests. Run from v4 with python -m unittest perception.test_perception."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from . import run, verify


class PerceptionTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir="/dev/shm")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.images, self.views, self.truth = [], [], []
        for i in range(2):
            center = (130 + i * 60, 200)
            image = np.full((400, 400, 3), 100, np.uint8)
            mask = np.zeros((400, 400), np.uint8)
            cv2.circle(mask, center, 42, 255, -1)
            image[mask > 0] = [25, 230, 40]
            image[50:114, 300:364] = [120, 10, 80]
            path = str(self.root / f"input_{i}.png")
            self.assertTrue(cv2.imwrite(path, image))
            self.truth.append(mask > 0)
            self.images.append(path)
            cx = center[0] * 2.5
            self.views.append(dict(
                workspace=[[0, 0], [1000, 0], [1000, 1000], [0, 1000]],
                objects=[dict(id="target", box=[cx - 115, 385, cx + 115, 615])],
                obstacles=[dict(id="block", box=[740, 115, 920, 295])]))
        self.hints = dict(expected_ids=["target"], views=self.views)

    def test_shape_and_union(self):
        result = json.loads(json.dumps(run(self.images, "inspect", self.hints, self.root)))
        verdict = verify(result)
        self.assertTrue(verdict["passed"], verdict)
        for view, truth in zip(result["views"], self.truth):
            mask = cv2.imread(view["object_mask"], 0) > 0
            self.assertGreater((mask & truth).sum() / (mask | truth).sum(), .95)
            background = cv2.imread(view["background_mask"], 0)
            self.assertEqual(background[80, 350], 0)
            self.assertEqual(background[390, 10], 255)

    def test_reject_missing_or_corrupt(self):
        result = run(self.images, "inspect", self.hints, self.root)
        result["expected_ids"].append("absent")
        self.assertFalse(verify(result)["passed"])
        result["expected_ids"].pop()
        Path(result["views"][0]["background_mask"]).write_bytes(b"")
        self.assertFalse(verify(result)["passed"])

    def test_reject_duplicate_input(self):
        result = run(self.images[:1] * 2, "inspect", self.hints, self.root)
        self.assertFalse(verify(result)["passed"])

    def test_reject_invalid_prompt(self):
        self.views[0]["objects"][0]["box"][0] = -1
        with self.assertRaises(ValueError):
            run(self.images, "inspect", self.hints, self.root)


if __name__ == "__main__":
    unittest.main()
