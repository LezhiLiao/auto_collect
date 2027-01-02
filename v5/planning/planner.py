"""Task sketch -> bind to known training stops -> per-arm coarse paths.

The 75/150 defaults are a study budget, not a claim of universal coverage.
Selection distance matches the archived UR5e pose ablation. Do not feed these
paths to a robot: no IK, collision, synchronization or dynamic feasibility is
inferred from a historical pose. Positions in metres, joints in radians.
"""
import hashlib
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

DOF = {'ur5e': 6, 'franka': 7, 'yuejiang': 6}
BUDGET = {'objects': 75, 'background': 150}


def _digest(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, allow_nan=False).encode()).hexdigest()


def draft(robot, phase, scene, cfg):
    """May run during calibration. Keep image ROIs in image coordinates."""
    if robot not in DOF or phase not in BUDGET:
        raise ValueError('unknown robot or phase')
    p = cfg.get('planning', {})
    spec = p.get(phase, {})
    n = spec.get('count', BUDGET[phase])
    method = spec.get('method', p.get('method', 'fps'))
    if type(n) is not int or n <= 0 or method not in ('fps', 'uniform'):
        raise ValueError('expected positive count and fps or uniform')
    targets = list(dict.fromkeys(map(str, scene.get('object_ids', []))))
    regions = []
    for i, view in enumerate(scene.get('views', [])):
        rois = []
        if phase == 'objects':
            for obj in view.get('objects', []):
                key = str(obj['id'])
                if not scene.get('object_ids') and key not in targets:
                    targets.append(key)
                if key in targets:
                    rois.append({k: obj[k] for k in ('id', 'box', 'center', 'mask') if k in obj})
        regions.append({'input': i, 'image': view.get('image'), 'objects': rois,
                        'mask': view.get('workspace_mask' if phase == 'objects' else 'background_mask'),
                        'obstacles': view.get('obstacle_mask')})
    return dict(robot=robot, phase=phase, count=n, method=method,
                targets=targets if phase == 'objects' else [], regions=regions,
                count_unit='individual arm camera stops', hardware_executable=False,
                translation_m=0.025, rotation_deg=8.0,
                require_joints=bool(p.get('require_joints', False)),
                joint_limits=p.get('joint_limits', {}), camera_bounds_m=p.get('camera_bounds_m', {}),
                max_joint_gap_rad=p.get('max_joint_gap_rad'), max_camera_gap_m=p.get('max_camera_gap_m'),
                min_visible=spec.get('min_visible', 0) if phase == 'objects' else 0)


def _candidate(i, row, phase):
    T = row.get('T_base_camera', row.get('t_base_camera', row.get('c2w')))
    T = np.asarray(T, dtype=float)
    if T.size != 16 or not np.isfinite(T).all():
        raise ValueError(f'pool[{i}]: missing/nonfinite 4x4 pose')
    q = row.get('q')
    vis = row.get('visible')
    if isinstance(vis, dict):
        vis = [name for name, seen in vis.items() if seen]
    if vis is not None and not isinstance(vis, (list, tuple)):
        raise ValueError(f'pool[{i}]: visible must be a list of target ids')
    return dict(pool_index=i, stop=row['stop'], frame=row.get('frame'), batch=row.get('batch'),
                arm=row.get('arm', 'wrist'), phase=phase, role='train',
                sync_id=row.get('sync_id'), T_base_camera=T.reshape(4, 4).tolist(),
                intended_target=row.get('target'),
                q=None if q is None else np.asarray(q, dtype=float).tolist(),
                visible=None if vis is None else sorted(set(map(str, vis))))


def _order(row):
    stop = str(row['stop'])
    return str(row['batch']), (0, int(stop)) if stop.isdecimal() else (1, stop), row['pool_index']


def _quotas(groups, count):
    """Largest remainder apportionment, deterministic ties."""
    total = sum(map(len, groups.values()))
    n = min(total, count)
    shares = {a: divmod(n * len(g), total) for a, g in groups.items()}
    quotas = {a: whole for a, (whole, _) in shares.items()}
    for arm in sorted(groups, key=lambda a: (-shares[a][1], a))[:n-sum(quotas.values())]:
        quotas[arm] += 1
    return quotas


def _select(rows, n, spec):
    if n == 0:
        return []
    if spec['method'] == 'uniform':
        index = np.rint(np.linspace(0, len(rows)-1, n)).astype(int)
    else:
        T = np.array([v['T_base_camera'] for v in rows])
        x = np.column_stack((T[:, :3, 3] / spec['translation_m'],
                             T[:, :3, :3].reshape(-1, 9) /
                             (math.sqrt(2) * math.radians(spec['rotation_deg']))))
        j = int(np.argmin(np.sum((x - x.mean(axis=0))**2, axis=1)))
        index = []
        nearest = np.full(len(rows), np.inf)
        for _ in range(n):
            index.append(j)
            nearest = np.minimum(nearest, np.sum((x - x[j])**2, axis=1))
            nearest[j] = -1
            j = int(nearest.argmax())
    for rank, j in enumerate(index):
        rows[j]['selection_rank'] = rank
    return [rows[j] for j in sorted(index)]


def _edge(a, b):
    T, U = [np.array(v['T_base_camera']) for v in (a, b)]
    distance = np.linalg.norm(T[:3, 3] - U[:3, 3])
    angle = np.arccos(np.clip((np.trace(T[:3, :3].T @ U[:3, :3])-1)/2, -1, 1))
    dq = None
    if a['q'] is not None and b['q'] is not None and len(a['q']) == len(b['q']):
        dq = (np.array(b['q']) - a['q']).tolist()
    return dict(start=a['pool_index'], end=b['pool_index'], distance_m=float(distance),
                rotation_deg=math.degrees(angle), delta_q=dq)


def coarse_samples(result, arm, max_step_rad=0.10):
    """Offline interpolation for plotting joint paths, without timing or commands."""
    if not math.isfinite(max_step_rad) or max_step_rad <= 0:
        raise ValueError('max_step_rad must be positive')
    path = [v['q'] for v in result['views'] if v['arm'] == arm]
    if not path or None in path:
        raise ValueError('joint data unavailable for this arm')
    yield path[0]
    for a, b in zip(path, path[1:]):
        n = max(1, math.ceil(np.max(np.abs(np.subtract(a, b))) / max_step_rad))
        yield from np.linspace(a, b, n+1)[1:].tolist()


def run(robot, phase, pool, scene, cfg, outdir):
    """Bind a planning sketch to historical training rows. Does not run verify."""
    spec = draft(robot, phase, scene, cfg)
    groups = defaultdict(list)
    seen = set()
    for i, row in enumerate(pool):
        if row.get('role') != 'train' or row.get('phase', phase) != phase or row.get('robot', robot) != robot:
            continue
        candidate = _candidate(i, row, phase)
        arm = candidate['arm']
        key = arm, candidate['batch'], str(candidate['stop'])
        if key in seen:
            raise ValueError(f'duplicate training stop {key}')
        seen.add(key)
        groups[arm].append(candidate)
    quotas = _quotas(groups, spec['count'])
    views, trajectories = [], {}
    for arm, group in groups.items():
        chosen = _select(sorted(group, key=_order), quotas[arm], spec)
        trajectories[arm] = {'pool_indices': [v['pool_index'] for v in chosen],
                             'edges': [_edge(a, b) for a, b in zip(chosen, chosen[1:])]}
        views.extend(chosen)
    observed = [v['visible'] for v in views if v['visible'] is not None]
    coverage = {t: sum(t in ids for ids in observed) for t in spec['targets']}
    intended = Counter(v['intended_target'] for v in views if v['intended_target'])
    sync = [v['sync_id'] for v in views]
    path = Path(outdir) / f'{phase}_plan.json'
    result = dict(robot=robot, phase=phase, source='offline_training_pool', hardware_executable=False,
                  collision_checked=False, ik_checked=False, draft=spec, path=str(path),
                  pool_size=len(pool), eligible={a: len(g) for a, g in groups.items()},
                  per_arm=quotas, count=len(views), views=views, trajectories=trajectories,
                  known_visibility=len(observed), target_counts=coverage, intended_target_counts=dict(intended),
                  sync_groups=len(set(sync)) if sync and None not in sync else None,
                  pool_indices=[v['pool_index'] for v in views],
                  source_sha256=_digest([spec, views]))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False), encoding='utf8')
    return result
