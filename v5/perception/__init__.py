"""Two-view prompt-guided perception. No camera, robot or network access.

Call run(images, task, hints, outdir) with two image paths and a task string.
hints["views"] follows the image order. Each view has a workspace polygon
[[x,y], ...], objects and optionally obstacles, each a list of
{"id": "stable_instance_id", "box": [left, top, right, bottom]}.
Use 0..1000 coordinates after EXIF orientation. An invisible instance may
be omitted in a view. Optional hints["expected_ids"] specifies required
objects over the union. The table polygon comes from the visual agent.
Masks are in the oriented, resized raster. No 3D or clearance inference.
"""
from hashlib import sha256
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from .verification import verify

__all__ = ["run", "verify"]


def _polygon(points, w, h):
    xy = np.asarray(points, dtype=np.float64)
    if (xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 3
            or not ((xy >= 0) & (xy <= 1000)).all()):
        raise ValueError("workspace requires >=3 normalized points")
    pixels = np.rint(xy * [(w - 1) / 1000, (h - 1) / 1000]).astype(np.int32)
    mask = np.zeros((h, w), np.uint8)
    cv2.fillPoly(mask, [pixels], 255)
    return mask


def _segment(image, box):
    """Cut around one instance. Only the central component is retained."""
    h, w = image.shape[:2]
    x0, y0, x1, y1 = map(float, box)
    if not (0 <= x0 < x1 <= 1000 and 0 <= y0 < y1 <= 1000):
        raise ValueError("expected an ordered normalized xyxy box")
    left, top = int(x0 * w / 1000), int(y0 * h / 1000)
    right, bottom = int(np.ceil(x1 * w / 1000)), int(np.ceil(y1 * h / 1000))
    bw, bh = right - left, bottom - top
    if min(bw, bh) < 6:
        raise ValueError("instance box too small to segment")
    pad_x, pad_y = max(4, round(bw * .28)), max(4, round(bh * .28))
    x, y = max(0, left - pad_x), max(0, top - pad_y)
    crop = image[y:bottom + pad_y, x:right + pad_x]
    shape = crop.shape[:2]
    # Bound the cost of large prompts such as a robot arm.
    scale = min(1., 384 / max(shape))
    if scale < 1:
        crop = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    a, b, c, d = [round(n * scale) for n in (left - x, top - y, right - x, bottom - y)]
    dx, dy = max(1, round((c - a) * .09)), max(1, round((d - b) * .09))
    labels = np.full(crop.shape[:2], cv2.GC_BGD, np.uint8)
    labels[max(0, b - dy):d + dy, max(0, a - dx):c + dx] = cv2.GC_PR_BGD
    labels[b:d, a:c] = cv2.GC_PR_FGD
    cx, cy = (a + c) // 2, (b + d) // 2
    labels[cy - dy:cy + dy, cx - dx:cx + dx] = cv2.GC_FGD
    if np.count_nonzero(labels == cv2.GC_BGD) < 5:
        raise ValueError("instance prompt needs background context")
    # Exactly one bounded segmentation call per detection, no retries.
    cv2.setRNGSeed(0)
    cv2.grabCut(crop, labels, None, None, None, 3, cv2.GC_INIT_WITH_MASK)
    _, components = cv2.connectedComponents(labels & 1)
    keep = (components == components[cy, cx]).astype(np.uint8) * 255
    if scale < 1:
        keep = cv2.resize(keep, shape[::-1], interpolation=cv2.INTER_NEAREST)
    mask = np.zeros((h, w), np.uint8)
    mask[y:y + shape[0], x:x + shape[1]] = keep
    return mask


def _instances(image, prompts):
    """Resolve ambiguous overlaps only where two masks claim the same pixel."""
    h, w = image.shape[:2]
    owner = np.full((h, w), -1, np.int32)
    distance = np.full((h, w), np.inf, np.float32)
    for idx, prompt in enumerate(prompts):
        x0, y0, x1, y1 = box = list(map(float, prompt["box"]))
        yy, xx = np.nonzero(_segment(image, box))
        dx = ((xx + .5) * 1000 / w - (x1 + x0) / 2) / (x1 - x0)
        dy = ((yy + .5) * 1000 / h - (y1 + y0) / 2) / (y1 - y0)
        d = (dx * dx + dy * dy).astype(np.float32)
        take = d < distance[yy, xx]
        yy, xx = yy[take], xx[take]
        distance[yy, xx] = d[take]
        owner[yy, xx] = idx
    for idx, prompt in enumerate(prompts):
        yield idx, prompt, (owner == idx).astype(np.uint8) * 255


def _view(source, hints, directory):
    directory.mkdir(parents=True, exist_ok=True)

    def save(name, mask):
        dst = directory / (name + ".png")
        if not cv2.imwrite(str(dst), mask):
            raise OSError(str(dst))
        return str(dst)

    data = Path(source).read_bytes()
    image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("unreadable image " + str(source))
    sh, sw = image.shape[:2]
    if max(sh, sw) > 1600:
        scale = 1600 / max(sh, sw)
        image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    h, w = image.shape[:2]
    workspace = _polygon(hints["workspace"], w, h)
    result = dict(image=str(source), image_sha256=sha256(data).hexdigest(),
                  source_width=sw, source_height=sh, width=w, height=h,
                  workspace=hints["workspace"], workspace_mask=save("workspace", workspace))
    background = workspace.copy()
    for group in ("objects", "obstacles"):
        entries = result[group] = []
        union = np.zeros_like(workspace)
        for idx, prompt, mask in _instances(image, hints.get(group, [])):
            box = list(map(float, prompt["box"]))
            moments = cv2.moments(mask, binaryImage=True)
            area = int(moments["m00"])
            center = [1000 * (moments[k] / max(area, 1) + .5) / size
                      for k, size in (("m10", w), ("m01", h))]
            entries.append(dict(id=prompt["id"], box=box, center=center, area_px=area,
                                mask=save(f"{group}_{idx:03d}", mask)))
            union |= mask
        result[group[:-1] + "_mask"] = save(group[:-1] + "_union", union)
        background[union > 0] = 0
    result["background_mask"] = save("background", background)
    return result


def run(images, task, hints, outdir):
    """Produce masks only. The independent verifier is called by the coordinator."""
    start = perf_counter()
    if len(images) != 2 or len(hints["views"]) != 2 or not task.strip():
        raise ValueError("expected two images, two view prompts and a nonempty task")
    views = [_view(path, view, Path(outdir).resolve() / f"view_{idx}")
             for idx, (path, view) in enumerate(zip(images, hints["views"]))]
    ids = sorted({entry["id"] for view in views for entry in view["objects"]})
    return dict(schema="perception.v1", task=task, views=views, object_ids=ids,
                expected_ids=hints.get("expected_ids", []), elapsed_s=perf_counter() - start)
