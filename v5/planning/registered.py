"""Independent numerical preparation for a registered scene. Never actuates.

Requires PYTHONPATH=../v3 and a vetted pure numerical AutoCollect v3
adapter. The controller argument is a data snapshot, never a live driver.
"""
from copy import deepcopy
import json
from pathlib import Path
import time

import numpy as np

from .planner import BUDGET, DOF, _digest


def _vector(a, n):
    x = np.asarray(a, dtype=float)
    if x.shape != (n,) or not np.isfinite(x).all():
        raise ValueError(f'expected {n} finite coordinates')
    return x


def _validate_scene(scene, phase, usable):
    if scene.get('units') != 'm' or scene.get('registered') is not True or not scene.get('frame'):
        raise ValueError('need registered metric scene and coordinate frame')
    if scene.get('phase', phase) != phase:
        raise ValueError('scene phase mismatch')
    if phase == 'background' and scene.get('objects'):
        raise ValueError('background geometry must reflect cleared workspace')
    if not np.isfinite(scene['table']['z_m']):
        raise ValueError('invalid table height')
    for key in (('objects',) if phase == 'objects' else ('operation_regions', 'context_regions')):
        if not scene[key]:
            raise ValueError(f'no registered {key}')
        for item in scene[key]:
            _vector(item['center_m'], 3)
            if not item['id'] or min(_vector(item['size_m'], 3)) <= 0:
                raise ValueError('invalid region dimensions')
    for box in scene['keepouts']:
        if not box['id'] or np.any(_vector(box['min_m'], 3) >= _vector(box['max_m'], 3)):
            raise ValueError('invalid obstacle')
    intr = usable['intrinsics']
    x0, y0, x1, y1 = _vector(usable['allowed_rect_xyxy'], 4)
    if not (0 <= x0 < x1 <= intr['width'] and 0 <= y0 < y1 <= intr['height']
            and min(_vector([intr['fx'], intr['fy']], 2)) > 0):
        raise ValueError('invalid calibrated field of view')
    _vector([intr['ppx'], intr['ppy']], 2)


def _bind(robot, arm, phase, cfg, controller, scene, usable, count):
    if robot not in DOF or phase not in BUDGET:
        raise ValueError('unknown robot or phase')
    if arm not in (('left', 'right') if robot == 'yuejiang' else ('wrist',)):
        raise ValueError('one active arm required')
    _validate_scene(scene, phase, usable)
    effective = deepcopy(cfg)
    if effective.get('mode') not in ('demo', 'real') or effective.get('version') != 3:
        raise ValueError('expected expanded v3 numerical planning profile, not replay')
    real = effective['mode'] == 'real'
    if controller.get('source') != ('current' if real else 'synthetic'):
        raise ValueError('controller snapshot provenance mismatch')
    if any(controller[k] != value for k, value in
           [('robot', robot), ('arm', arm), ('frame', scene['frame'])]):
        raise ValueError('controller arm or base frame mismatch')
    if robot == 'yuejiang':
        if count is None:
            raise ValueError('provide per-arm allocation, not the joint phase budget')
        parked = 'right' if arm == 'left' else 'left'
        if not any(b.get('parked_arm') == parked for b in scene['keepouts']):
            raise ValueError('parked arm envelope absent')
    p, model = effective['planning'], effective['robot']
    p[phase]['count'] = count if count is not None else BUDGET[phase]
    if type(p[phase]['count']) is not int or not 1 <= p[phase]['count'] <= BUDGET[phase]:
        raise ValueError('invalid v4 phase quota')
    if phase == 'objects' and len(scene['objects']) > p[phase]['count']:
        raise ValueError('fewer camera stops than task objects')
    p['local_repair_attempts'] = 0
    if p['dense_step_rad'] > .004 or not .04 <= p['clearance_m'] or p['max_seconds'] > 300:
        raise ValueError('invalid v3 verification spacing, clearance or budget')
    if model['control'].get('mode') != 'provided_controller':
        raise ValueError('requires provided controller profile')
    q = _vector(controller['q'], DOF[robot] if real else 6)
    model['initial_q'] = q.tolist()
    model['active_arm'] = arm
    effective['controller_snapshot_hash'] = _digest(controller)
    if real:
        if not model.get('adapter') or controller.get('idle') is not True or not controller.get('state_id'):
            raise ValueError('need numerical adapter and identified idle snapshot')
        if not all(usable.get(k) for k in ('serial','stream','mount_hash','calibration_hash')):
            raise ValueError('missing wrist calibration provenance')
        if (scene.get('calibration_hash') != usable['calibration_hash']
                or not scene.get('registration_hash')):
            raise ValueError('scene/hand-eye binding mismatch')
        if model.get('setup', 'single') != 'single':
            raise ValueError('provide the active arm model in its planning frame')
        from autocollect.joint_limits import controller_bounds
        controller_bounds(effective, np.full(q.shape, -np.inf), np.full(q.shape, np.inf))
    from autocollect.config import load
    return load(data=effective)


def plan_registered(robot, phase, scene, usable, cfg, controller, outdir, *, arm='wrist', count=None):
    """Return a numerical proposal plus the verdict of one independent path check.

    Invoke once per active arm and phase. Exceptions stop this stage. No recovery,
    reconnect, control action, or retry. The demo adapter uses six virtual axes.
    """
    start = time.monotonic()
    effective = _bind(robot, arm, phase, cfg, controller, scene, usable, count)
    from autocollect.planner import make_plan, verify_plan
    deadline = start + effective['planning']['max_seconds']
    raw = make_plan(effective, dict(scene, phase=phase), usable, phase, deadline=deadline)
    proposal = json.loads(json.dumps(raw, allow_nan=False))
    generated = time.monotonic()
    if not np.allclose(proposal['initial_q'], controller['q'], rtol=0, atol=1e-8):
        raise ValueError('adapter start differs from controller snapshot')
    verdict = verify_plan(proposal, effective, deadline=deadline)
    end = time.monotonic()
    if end > deadline:
        raise TimeoutError('numerical planning deadline elapsed')
    if verdict['status'] != 'passed' or not verdict['independent']:
        raise ValueError('independent path check failed')
    result = dict(source='registered_numeric', robot=robot, arm=arm, phase=phase,
                  mode=effective['mode'], count=len(proposal['views']),
                  hardware_executable=False, plan=proposal, verification=verdict,
                  plan_seconds=generated-start, verification_seconds=end-generated,
                  snapshot_hash=effective['controller_snapshot_hash'])
    dest = Path(outdir) / f'{robot}_{arm}_{phase}_registered.json'
    dest.parent.mkdir(parents=True, exist_ok=True)
    with dest.open('x', encoding='utf-8') as fp:
        json.dump(result, fp, ensure_ascii=False, allow_nan=False)
    return result
