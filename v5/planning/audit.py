"""One finite pass over the selected data. No auto-repair or robot calls."""
from collections import Counter, defaultdict

import numpy as np

from .planner import DOF, BUDGET, _digest


def _inside(x, limits):
    lo, hi = (np.asarray(limits[k], float) for k in ('lower', 'upper'))
    return x.shape == lo.shape == hi.shape and np.all((lo <= x) & (x <= hi))


def _audit(r, errors, warnings, arms):
    p, views = r['draft'], r['views']
    robot, phase = p['robot'], p['phase']
    if (r['hardware_executable'] is not False or p['hardware_executable'] is not False
            or r['source'] != 'offline_training_pool' or r['collision_checked'] or r['ik_checked']):
        errors.append('invalid offline provenance')
    if r['robot'] != robot or r['phase'] != phase or phase not in BUDGET:
        errors.append('robot or phase mismatch')
    if _digest([p, views]) != r['source_sha256']:
        errors.append('source rows or planning request changed')
    if len(views) != r['count'] or len(views) != p['count'] or not views:
        errors.append(f"need {p['count']} eligible views, got {len(views)}")
    if robot == 'yuejiang' and len(set(v['arm'] for v in views)) != 2:
        errors.append('dual-arm plan requires both arms')
    if robot != 'yuejiang' and len(set(v['arm'] for v in views)) != 1:
        errors.append('single-arm plan requires one arm')
    indices = [v['pool_index'] for v in views]
    if (r['pool_indices'] != indices or len(set(indices)) != len(views)
            or any(type(i) is not int or not 0 <= i < r['pool_size'] for i in indices)):
        errors.append('duplicate, out-of-range or mismatched source indices')
    seen = set()
    known = missing_q = 0
    target_counts = Counter()
    for v in views:
        a = v['arm']
        key = a, v['batch'], str(v['stop'])
        if (key in seen or not a or v['stop'] in ('', None) or v['role'] != 'train'
                or v['phase'] != phase):
            errors.append(f'invalid or duplicate training stop {key}')
        seen.add(key)
        arms[a].append(v)
        T = np.asarray(v['T_base_camera'], float)
        R = T[:3, :3]
        if (T.shape != (4, 4) or not np.isfinite(T).all()
                or not np.allclose(T[3], [0, 0, 0, 1], atol=1e-6)
                or not np.allclose(R.T @ R, np.eye(3), atol=1e-4)
                or abs(np.linalg.det(R)-1) > 1e-4):
            errors.append(f'invalid rigid transform {key}')
        if a in p['camera_bounds_m'] and not _inside(T[:3, 3], p['camera_bounds_m'][a]):
            errors.append(f'camera outside configured region {key}')
        if v['q'] is None:
            missing_q += 1
        else:
            q = np.asarray(v['q'], float)
            if (q.shape != (DOF[robot],) or not np.isfinite(q).all()
                    or (a in p['joint_limits'] and not _inside(q, p['joint_limits'][a]))):
                errors.append(f'invalid joints {key}')
        if v['visible'] is not None:
            known += 1
            target_counts.update(set(v['visible']))
    if missing_q:
        (errors if p['require_joints'] else warnings).append(
            f'{missing_q}/{len(views)} stops lack joints; incomplete joint path')
    if any(a not in p['joint_limits'] for a in arms) and missing_q < len(views):
        warnings.append('joint limits not supplied for every arm')
    if any(a not in p['camera_bounds_m'] for a in arms):
        warnings.append('camera bounds not supplied for every arm')
    if set(arms) != set(r['trajectories']) or set(arms) != set(r['per_arm']):
        errors.append('trajectory arm mismatch')
    total = sum(r['eligible'].values())
    for arm, seq in arms.items():
        trajectory = r['trajectories'][arm]
        expected = r['eligible'][arm] * p['count'] / total
        if (len(seq) != r['per_arm'][arm] or abs(len(seq) - expected) >= 1
                or len(seq) > r['eligible'][arm]
                or sorted(v['selection_rank'] for v in seq) != list(range(len(seq)))):
            errors.append(f'{arm}: invalid per-arm quota or rank')
        if trajectory['pool_indices'] != [v['pool_index'] for v in seq] or len(trajectory['edges']) != len(seq)-1:
            errors.append(f'{arm}: broken path')
        for e, u, v in zip(trajectory['edges'], seq, seq[1:]):
            if e['start'] != u['pool_index'] or e['end'] != v['pool_index']:
                errors.append(f'{arm}: broken source sequence')
            T, U = [np.asarray(row['T_base_camera']) for row in (u, v)]
            d = np.linalg.norm(T[:3, 3] - U[:3, 3])
            angle = np.rad2deg(np.arccos(np.clip((np.sum(T[:3, :3]*U[:3, :3])-1)/2, -1, 1)))
            if (not np.isclose(d, e['distance_m']) or not np.isclose(angle, e['rotation_deg'], atol=1e-5)
                    or (p['max_camera_gap_m'] is not None and d > p['max_camera_gap_m'])):
                errors.append(f'{arm}: inconsistent or excessive camera step')
            if u['q'] is None or v['q'] is None:
                if e['delta_q'] is not None:
                    errors.append(f'{arm}: missing joint source')
            else:
                dq = np.subtract(v['q'], u['q'])
                if (np.shape(e['delta_q']) != dq.shape or not np.allclose(e['delta_q'], dq)
                        or (p['max_joint_gap_rad'] is not None and max(abs(dq)) > p['max_joint_gap_rad'])):
                    errors.append(f'{arm}: inconsistent or excessive joint step')
    if p['targets'] and known < len(views):
        warnings.append(f'visibility known at {known}/{len(views)} stops')
    expected_counts = {t: target_counts[t] for t in p['targets']}
    if known != r['known_visibility'] or expected_counts != r['target_counts']:
        errors.append('visibility counts inconsistent')
    for t, n in expected_counts.items():
        if n < p['min_visible']:
            errors.append(f'{t}: only {n} confirmed views')
        elif n == 0 and known:
            warnings.append(f'{t}: no confirmed views')
    if len(arms) > 1:
        warnings.append('budget counts individual camera stops; no simultaneous motion inferred')


def verify(result):
    """Inspect once. Passing certifies offline connectivity, never robot feasibility."""
    errors, warnings, arms = [], [], defaultdict(list)
    try:
        _audit(result, errors, warnings, arms)
    except (KeyError, ValueError, TypeError, IndexError, ArithmeticError, AttributeError) as exc:
        errors.append(f'invalid plan: {exc}')
    return {'passed': not errors, 'reasons': list(dict.fromkeys(errors)),
            'warnings': warnings, 'count': sum(map(len, arms.values())),
            'per_arm': {a: len(v) for a, v in arms.items()}, 'hardware_executable': False}
