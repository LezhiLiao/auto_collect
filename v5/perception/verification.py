"""Single-pass checks on already produced masks. Never invokes the segmenter."""
from pathlib import Path

import cv2
import numpy as np


def _check_view(view, reasons, index):
    h, w = view["height"], view["width"]

    def require(condition, message):
        if not condition:
            reasons.append(f"view {index} {message}")

    def load(path):
        if not Path(path).is_file():
            raise ValueError(f"mask missing {path}")
        m = cv2.imread(path, cv2.IMREAD_UNCHANGED)
        if m is None or m.shape != (h, w) or m.dtype != np.uint8 or np.any((m != 0) & (m != 255)):
            raise ValueError(f"invalid binary mask {path}")
        return m != 0

    workspace = load(view["workspace_mask"])
    require(workspace.mean() >= .01, "workspace below 1% of image")
    free = workspace.copy()
    seen, objects = set(), set()
    for group in ("objects", "obstacles"):
        union = np.zeros_like(workspace)
        for entry in view[group]:
            uid = entry["id"]
            require(isinstance(uid, str) and uid.strip() and uid not in seen, f"invalid/duplicate id {uid}")
            seen.add(uid)
            mask = load(entry["mask"])
            size = int(mask.sum())
            require(size == entry["area_px"], f"{uid} inconsistent area")
            x0, y0, x1, y1 = entry["box"]
            require(0 <= x0 < x1 <= 1000 and 0 <= y0 < y1 <= 1000, f"{uid} invalid prompt")
            box_area = (x1 - x0) * (y1 - y0) * w * h / 1e6
            require(size >= max(16, .08 * box_area), f"{uid} insufficient foreground support")
            require(size < 1.33 * box_area, f"{uid} fills padded search window")
            yy, xx = np.nonzero(mask)
            if size:
                center = [(xx.mean() + .5) * 1000 / w, (yy.mean() + .5) * 1000 / h]
                require(np.allclose(center, entry["center"], atol=1e-4), f"{uid} inconsistent centroid")
                require(x0 <= center[0] <= x1 and y0 <= center[1] <= y1, f"{uid} centroid outside box")
            if group == "objects":
                objects.add(uid)
                require(np.count_nonzero(mask & workspace) >= .2 * size, f"{uid} outside workspace")
                require(not np.any(mask & union), f"{uid} overlapping targets")
            union |= mask
        require(np.array_equal(union, load(view[group[:-1] + "_mask"])), f"{group} union mismatch")
        free &= ~union
    require(np.array_equal(free, load(view["background_mask"])), "background mismatch")
    require(free.sum() >= .05 * workspace.sum(), "insufficient visible background")
    return objects


def verify(result):
    """Test mask structure and plausibility, not semantic or physical correctness."""
    reasons, ids = [], set()
    try:
        if result["schema"] != "perception.v1" or len(result["views"]) != 2 or not result["task"].strip():
            raise ValueError("expected two views and a task")
        if len({v["image_sha256"] for v in result["views"]}) != 2:
            reasons.append("duplicate input image")
        for i, view in enumerate(result["views"]):
            ids |= _check_view(view, reasons, i)
        if not ids or sorted(ids) != result["object_ids"]:
            reasons.append("missing or inconsistent object IDs")
        missing = set(result["expected_ids"]) - ids
        if missing:
            reasons.append("missing expected targets " + ", ".join(sorted(missing)))
    except (KeyError, IndexError, TypeError, OSError, ValueError, AttributeError, cv2.error) as exc:
        reasons.append(str(exc))
    return dict(passed=not reasons, reasons=reasons, object_ids=sorted(ids))
