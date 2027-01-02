"""Offline eye-in-hand calibration. T_A_B maps points from B to A, metres."""
from itertools import combinations
import json
from pathlib import Path
import time

import numpy as np

# As in yuejiang/solve_handeye.py. Override from the device profile before a run.
DEFAULTS = dict(min_train=9, min_holdout=3, max_translation_m=.008,
                max_rotation_deg=2., max_mount_m=.35)


def _pose(value):
    a = np.asarray(value, dtype=float)
    if (a.shape != (4, 4) or not np.isfinite(a).all()
            or not np.allclose(a[3], [0, 0, 0, 1], atol=1e-7)
            or not np.allclose(a[:3, :3].T @ a[:3, :3], np.eye(3), atol=1e-5)
            or np.linalg.det(a[:3, :3]) < 0):
        raise ValueError("expected a finite rigid 4x4 transform")
    return a


def _rotation(matrix):
    u, _, vt = np.linalg.svd(matrix)
    return u @ np.diag([1., 1., np.linalg.det(u @ vt)]) @ vt


def _logs(rotations):
    # Rotation vectors for local calibration motions. Near-pi flips are ambiguous.
    angle = np.arccos(np.clip((np.trace(rotations, axis1=1, axis2=2)-1)/2, -1, 1))
    if np.any(np.pi - angle < 1e-5):
        raise ValueError("ambiguous 180 degree relative rotation")
    skew = rotations - rotations.transpose(0, 2, 1)
    return skew[:, [2, 0, 1], [1, 2, 0]] / (2*np.sinc(angle[:, None]/np.pi))


def _solve(train):
    # Park-Martin: B_i X C_i = B_j X C_j -> A X = X D.
    base, camera = (np.stack([p[i] for p in train]) for i in (1, 2))
    i, j = np.array(list(combinations(range(len(train)), 2))).T
    a = np.linalg.inv(base[i]) @ base[j]
    d = camera[i] @ np.linalg.inv(camera[j])
    correlation = _logs(a[:, :3, :3]).T @ _logs(d[:, :3, :3])
    singular = np.linalg.svd(correlation, compute_uv=False)
    if singular[1] < max(1e-8, singular[0]*1e-5):
        raise ValueError("insufficient independent rotation axes")
    x = np.eye(4)
    x[:3, :3] = _rotation(correlation)
    lhs = (a[:, :3, :3] - np.eye(3)).reshape(-1, 3)
    rhs = (d[:, :3, 3] @ x[:3, :3].T - a[:, :3, 3]).ravel()
    x[:3, 3], _, rank, _ = np.linalg.lstsq(lhs, rhs, rcond=None)
    if rank < 3:
        raise ValueError("underconstrained translation")
    return _pose(x)


def _error(predicted, reference):
    delta = predicted[:3, :3] @ reference[:3, :3].T
    return (float(np.linalg.norm(predicted[:3, 3]-reference[:3, 3])),
            float(np.rad2deg(np.arccos(np.clip((np.trace(delta)-1)/2, -1, 1)))))


def _split(rows, n):
    explicit = any('role' in row for row in rows)
    train, held, ids, poses = [], [], set(), set()
    for i, row in enumerate(rows):
        role = row.get('role') if explicit else ('train' if i < len(rows)-n else 'validation')
        if role not in ('train', 'validation', 'heldout', 'holdout'):
            raise ValueError('incomplete or unknown sample roles')
        key = str(row['id'])
        base, camera = _pose(row['T_base_ee']), _pose(row['T_cam_target'])
        signature = tuple(base.round(7).ravel())
        if not key or key in ids or signature in poses:
            raise ValueError('duplicate sample id or end-effector pose: ' + key)
        ids.add(key)
        poses.add(signature)
        (train if role == 'train' else held).append((key, base, camera))
    return train, held, explicit


def _failures(arm, limits):
    errors = []
    if np.linalg.norm(_pose(arm['T_ee_camera'])[:3, 3]) >= limits['max_mount_m']:
        errors.append('mount offset exceeds profile')
    if arm['train_count'] < limits['min_train'] or arm['holdout_count'] < limits['min_holdout']:
        errors.append('insufficient train or holdout observations')
    for key in ('translation_m', 'rotation_deg'):
        residual = arm['holdout_max_'+key]
        if residual is None or not 0 <= residual < limits['max_'+key]:
            errors.append('holdout '+key+' missing or outside tolerance')
    if 'reprojection' in arm:
        fit = arm['reprojection']
        limit = arm.get('max_frame_rms_px')
        if fit['jacobian_rank'] != 12:
            errors.append('rank-deficient reprojection')
        for role, ids in (('train', arm['train_ids']), ('validation', arm['holdout_ids'])):
            scores = fit['joint'][role]['frames']
            if [s['id'] for s in scores] != ids:
                errors.append(role + ' corner ids differ from poses')
            if any(not np.isfinite(s['rms_px']) or s['rms_px'] < 0 or
                   (limit is not None and s['rms_px'] >= limit) for s in scores):
                errors.append(role + ' reprojection outside tolerance')
    return errors


def _arm(item, limits, policy, with_corners, pixel_limit):
    rows = item.get('pairs') or []
    train, held, explicit = _split(rows, limits['min_holdout'])
    enough = len(train) >= limits['min_train'] and len(held) >= limits['min_holdout']
    result = dict(mode='missing', status='missing', source=item.get('source'),
                  independently_validated=False, T_ee_camera=None, reasons=[],
                  train_count=len(train), holdout_count=len(held),
                  train_ids=[p[0] for p in train], holdout_ids=[p[0] for p in held],
                  holdout_max_translation_m=None, holdout_max_rotation_deg=None)
    if enough and policy != 'reuse':
        result['mode'] = 'solve'
        if with_corners and item.get('corners') is not None:
            from .reprojection import from_export
            fit = from_export(item, item['corners'])
            x = _pose(fit['T_ee_camera'])
            result.update(reprojection=fit, max_frame_rms_px=pixel_limit)
        else:
            x = _solve(train)
    elif item.get('T_ee_camera') is not None and policy != 'solve':
        result['mode'] = 'reuse'
        x = _pose(item['T_ee_camera'])
    else:
        result['reasons'] = ['no usable calibration or insufficient pose pairs']
        return result
    result['T_ee_camera'] = x.tolist()
    if np.linalg.norm(x[:3, 3]) >= limits['max_mount_m']:
        result.update(status='failed', reasons=['mount offset exceeds profile'])
        return result
    if not enough:
        result.update(status='unverified', reasons=['archived calibration lacks verification pairs'])
        return result
    # Estimate the fixed board pose from training observations only.
    if 'reprojection' in result:
        target = _pose(result['reprojection']['T_base_target'])
    else:
        target = np.mean([b @ x @ c for _, b, c in train], axis=0)
        target[:3, :3] = _rotation(target[:3, :3])
    result['T_base_target'] = target.tolist()
    residuals = []
    for key, b, c in held:
        observed = b @ x @ c
        t, r = _error(observed, target)
        residuals.append(dict(id=key, translation_m=t, rotation_deg=r, T_base_target=observed.tolist()))
        if 'reprojection' in result:
            residuals[-1].update(T_base_ee=b.tolist(), T_cam_target=c.tolist())
    result.update(holdout=residuals, holdout_max_translation_m=max(p['translation_m'] for p in residuals),
                  holdout_max_rotation_deg=max(p['rotation_deg'] for p in residuals))
    errors = _failures(result, limits)
    if errors:
        result.update(status='failed', reasons=errors)
    elif result['mode'] == 'reuse' and not (explicit and item.get('independent_holdout') is True):
        result.update(status='unverified', reasons=['held observations may have trained the archived transform'])
    else:
        result.update(status='verified', independently_validated=True)
    return result


def _registration(data, arms, limits):
    """Optional shared-board base registration. Validate against the opposite arm's held views."""
    old = data.get('T_right_base_left_base')
    result = dict(status='unverified', T_right_base_left_base=None if old is None else _pose(old).tolist())
    if data.get('shared_static_target') is not True or not all(
            arms[k]['status'] == 'verified' for k in ('right', 'left')):
        return result
    right, left = (_pose(arms[k]['T_base_target']) for k in ('right', 'left'))
    rel = right @ np.linalg.inv(left) if old is None else _pose(old)
    errors = [_error(rel @ _pose(p['T_base_target']), right) for p in arms['left']['holdout']]
    errors.extend(_error(_pose(p['T_base_target']), rel @ left) for p in arms['right']['holdout'])
    t, r = np.max(errors, axis=0).tolist()
    return dict(mode='solve' if old is None else 'reuse', T_right_base_left_base=rel.tolist(),
                status='verified' if t < limits['max_translation_m'] and r < limits['max_rotation_deg'] else 'failed',
                max_translation_m=t, max_rotation_deg=r)


def run(robot, data, cfg, outdir):
    """Numerical replay only. No device I/O, networking or fallback retries."""
    return _run(robot, data, cfg, outdir, False)


def run_with_corners(robot, data, cfg, outdir):
    """Opt in to joint refinement for arms with normalized corner measurements."""
    return _run(robot, data, cfg, outdir, True)


def _run(robot, data, cfg, outdir, with_corners):
    start = time.monotonic()
    defaults = ['left', 'right'] if str(robot).lower() in ('yuejiang', 'dobot') else ['wrist']
    data, cfg = data or {}, cfg or {}
    required = list(cfg.get('required_arms', defaults))
    policy = cfg.get('policy', 'auto')
    limits = {**DEFAULTS, **cfg.get('thresholds', {})}
    if (not required or policy not in ('auto', 'solve', 'reuse')
            or set(limits) != set(DEFAULTS) or not all(np.isfinite(v) and v > 0 for v in limits.values())
            or type(limits['min_train']) is not int or limits['min_train'] < 3
            or type(limits['min_holdout']) is not int):
        raise ValueError('invalid hand-eye policy, required arms or thresholds')
    pixel_limit = cfg.get('max_frame_rms_px') if with_corners else None
    if pixel_limit is not None and not (np.isfinite(pixel_limit) and pixel_limit > 0):
        raise ValueError('invalid per-frame pixel tolerance')
    inputs = data.get('arms', {})
    arms = {}
    for name in dict.fromkeys(required + list(inputs)):
        try:
            arms[name] = _arm(inputs.get(name) or {}, limits, policy, with_corners, pixel_limit)
        except (ImportError, KeyError, ValueError, TypeError, np.linalg.LinAlgError) as exc:
            arms[name] = dict(status='failed', independently_validated=False, mode=policy,
                              T_ee_camera=None, reasons=[str(exc)])
    result = dict(robot=robot, required_arms=required, arms=arms, thresholds=limits)
    if {'right', 'left'} <= arms.keys():
        try:
            result['registration'] = _registration(data, arms, limits)
        except (ValueError, TypeError) as exc:
            result['registration'] = dict(status='failed', reason=str(exc))
    result['elapsed_s'] = time.monotonic()-start
    path = Path(outdir) / ('calibration_with_corners.json' if with_corners else 'calibration.json')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, allow_nan=False, indent=2), encoding='utf8')
    return result


def verify(result):
    """Verify per-arm numerical evidence. Separate replay eligibility from acceptance."""
    arms = result.get('arms', {})
    required = result.get('required_arms', [])
    reasons, unverified = [], []
    replay = bool(required)
    if not required:
        reasons.append('missing required arms')
    for name in dict.fromkeys(required + list(arms)):
        arm = arms.get(name, {})
        state = arm.get('status')
        try:
            limits = result['thresholds']
            if np.linalg.norm(_pose(arm.get('T_ee_camera'))[:3, 3]) >= limits['max_mount_m']:
                raise ValueError('invalid mount offset')
            if state == 'verified' and arm.get('independently_validated') is True:
                failures = _failures(arm, limits)
                if 'reprojection' in arm:
                    x = _pose(arm['T_ee_camera'])
                    target = _pose(arm['T_base_target'])
                    if [p['id'] for p in arm['holdout']] != arm['holdout_ids']:
                        failures.append('incomplete final holdout')
                    for row in arm['holdout']:
                        observed = _pose(row['T_base_ee']) @ x @ _pose(row['T_cam_target'])
                        m, deg = _error(observed, target)
                        if (not np.allclose(observed, _pose(row['T_base_target']), atol=1e-9, rtol=0)
                                or m >= limits['max_translation_m'] or deg >= limits['max_rotation_deg']):
                            failures.append('final transform inconsistent with holdout ' + row['id'])
                if failures:
                    raise ValueError(', '.join(failures))
                continue
            if state == 'unverified' and arm.get('mode') == 'reuse':
                unverified.append(name)
            else:
                replay = False
            reasons.append(name + ': ' + ', '.join(arm.get('reasons') or ['missing evidence']))
        except (ValueError, TypeError, KeyError) as exc:
            replay = False
            reasons.append(name + ': ' + ', '.join(arm.get('reasons') or [str(exc)]))
    registration = result.get('registration', {}).get('status')
    if (registration == 'verified' and {'right', 'left'} <= arms.keys()
            and any('reprojection' in a for a in arms.values())):
        try:
            checked = _registration(dict(shared_static_target=True,
                T_right_base_left_base=result['registration']['T_right_base_left_base']), arms, result['thresholds'])
            registration = checked['status']
        except (ValueError, KeyError, TypeError):
            registration = 'failed'
    if {'right', 'left'} <= arms.keys() and registration != 'verified':
        reasons.append('dual-arm registration ' + (registration or 'missing'))
        if registration == 'failed':
            replay = False
    return dict(passed=not reasons, reasons=reasons, independently_validated=not reasons,
                replay_usable=replay, unverified_arms=unverified, registration=registration)
