"""Small-motion sampling through an injected profile-bound device session only.

The adapter owns cancellation, motion and physical safety. open_verified_handeye
must validate the single local trajectory, start state, board, camera bindings and
controller limits, then return a context manager bound to that exact plan. Each
move_and_capture completes one certified segment and records a stationary image
and robot pose on the server. Session exit must stop safely on an unknown outcome.
No adapter is loaded here. The offline replay entry point never invokes this tool.
"""
import time

from . import _pose


def collect_pairs(device, plan, arm_names, *, timeout_s=180., on_progress=None):
    """Return data for calibration.run. Absolute deadlines use the monotonic clock."""
    if not 0 < timeout_s <= 180 or not arm_names or len(set(arm_names)) != len(arm_names):
        raise ValueError('invalid time budget or arm names')
    start = time.monotonic()
    deadline = start + timeout_s
    arms = {name: {'pairs': [], 'source': 'profile_handeye_capture'} for name in arm_names}
    with device.open_verified_handeye(plan, tuple(arm_names), deadline) as session:
        if session.verified is not True or not 0 < session.count <= session.profile_max_samples:
            raise ValueError('invalid or unverified calibration plan')
        for index in range(session.count):
            if time.monotonic() >= deadline or session.cancelled:
                raise InterruptedError('hand-eye cancelled or timed out')
            batch = session.move_and_capture(index, deadline)
            if time.monotonic() >= deadline or session.cancelled:
                raise InterruptedError('hand-eye cancelled or timed out')
            if batch.get('status') != 'settled_and_captured' or set(batch['pairs']) != set(arms):
                raise RuntimeError('unknown motion outcome or incomplete frame set')
            for name, sample in batch['pairs'].items():
                if (sample.get('synchronized') is not True or not sample.get('image_ref')
                        or not str(sample.get('id', ''))):
                    raise ValueError('missing synchronized image or sample id')
                row = dict(sample)
                for key in ('T_base_ee', 'T_cam_target'):
                    row[key] = _pose(sample[key]).tolist()
                arms[name]['pairs'].append(row)
            if on_progress:
                on_progress(dict(completed=index+1, planned=session.count,
                                 elapsed_s=time.monotonic()-start))
        shared = getattr(session, 'shared_static_target', False) is True
    return dict(arms=arms, shared_static_target=shared, capture_elapsed_s=time.monotonic()-start)


def collect_v3(driver, preflight, scene, *, timeout_s=180., on_progress=None):
    """Issue one handeye job to a pre-attached v3 AgentDriver, never a DemoDriver.

    The installed, authorized worker is responsible for safe bounded local
    motion and stopping the controller. It must provide calibration.arms as in
    run(), including synchronized image references. A queue timeout requests
    cancellation only. The controller state remains unknown until the worker
    acknowledges stopping. The offline coordinator never calls this bridge.
    """
    from threading import Timer
    run = driver.run
    if (run.cfg.get('mode') != 'real' or run.stop_requested or not 0 < timeout_s <= 180
            or not all(preflight.get(k) is True for k in
                       ('camera_test_passed', 'exposure_locked', 'geometry_verified'))):
        raise ValueError('missing active worker run or current device preflight')
    start = time.monotonic()
    timer = Timer(timeout_s, run.stop)
    timer.daemon = True
    timer.start()
    try:
        payload = dict(preflight=preflight, scene=scene, config=run.cfg, timeout_s=timeout_s)
        answer = driver.call('handeye', payload, on_progress)
    except InterruptedError as exc:
        if time.monotonic()-start >= timeout_s:
            raise TimeoutError('worker timeout; physical state unknown pending stop acknowledgment') from exc
        raise
    finally:
        timer.cancel()
        timer.join()
    if run.stop_requested or time.monotonic()-start >= timeout_s:
        raise InterruptedError('late hand-eye response discarded after cancellation')
    if answer.get('status') != 'passed':
        raise RuntimeError('hand-eye worker did not complete')
    view = answer.get('usable_view', {})
    if (view.get('established_during') != 'handeye' or not all(view.get(k) for k in
            ('serial', 'stream', 'mount_hash', 'intrinsics', 'allowed_rect_xyxy', 'calibration_hash'))):
        raise ValueError('missing usable camera view or calibration binding')
    data = answer.get('calibration') or {}
    if not data.get('arms'):
        raise ValueError('worker returned no calibration evidence')
    for arm in data['arms'].values():
        if not arm.get('pairs') or not all(
                row.get('synchronized') is True and row.get('image_ref') for row in arm['pairs']):
            raise ValueError('worker must return synchronized image/pose pairs')
    return dict(data, usable_view=view, capture_elapsed_s=time.monotonic()-start)
