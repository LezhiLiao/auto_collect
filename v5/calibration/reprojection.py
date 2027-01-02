"""Optional independent hand-eye and fixed-target joint refinement (SciPy).

Supply matching normalized image observations using the original lens model.
Only the training observations initialize and refine the fit. Focal lengths or
a supplied residual_scale_px convert normalized ray errors to pixel units.
"""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from . import _error, _pose, _rotation, _solve, _split


def _pack(matrix):
    return np.r_[Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]]


def _unpack(vector):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_rotvec(vector[:3]).as_matrix()
    result[:3, 3] = vector[3:]
    return result


def _residuals(poses, frames):
    points, scales, observed, indices = [], [], [], []
    for i, (key, _, _) in enumerate(poses):
        row = frames[key]
        obj = np.asarray(row['object_points_m'], dtype=float)
        xy = np.asarray(row['uv_normalized'], dtype=float)
        f = np.array([row['fx'], row['fy']], dtype=float)
        if 'residual_scale_px' in row:
            f[:] = float(row['residual_scale_px'])
        n = len(obj)
        if (n < 4 or obj.shape != (n, 3) or xy.shape != (n, 2)
                or not np.isfinite(obj).all() or not np.isfinite(xy).all()
                or not np.isfinite(f).all() or (f <= 0).any()):
            raise ValueError('malformed corner observation ' + key)
        points.extend(obj)
        scales.extend([f]*n)
        observed.extend(xy)
        indices.extend([i]*n)
    board = np.asarray(points)
    weights, uv = np.asarray(scales), np.asarray(observed)
    idx = np.asarray(indices)
    ee_base = np.linalg.inv(np.stack([b for _, b, _ in poses]))

    def evaluate(params):
        camera_board = np.linalg.inv(_unpack(params[:6])) @ ee_base @ _unpack(params[6:])
        xyz = np.einsum('nij,nj->ni', camera_board[idx, :3, :3], board) + camera_board[idx, :3, 3]
        if np.any(xyz[:, 2] <= 0):
            raise ValueError('target behind camera')
        return ((xyz[:, :2]/xyz[:, 2, None] - uv) * weights).ravel()

    return evaluate, idx


def _scores(poses, fn, index, params):
    squared = np.sum(fn(params).reshape(-1, 2)**2, axis=1)
    x, y = _unpack(params[:6]), _unpack(params[6:])
    rows = []
    for i, (key, b, c) in enumerate(poses):
        error_m, deg = _error(b @ x @ c, y)
        rows.append(dict(id=key, rms_px=float(np.sqrt(np.mean(squared[index == i]))),
                         translation_mm=1e3*error_m, rotation_deg=deg))
    return dict(rms_px=float(np.sqrt(np.mean(squared))),
                coordinate_rmse_px=float(np.sqrt(np.mean(squared)/2)),
                max_frame_rms_px=max(r['rms_px'] for r in rows),
                max_translation_mm=max(r['translation_mm'] for r in rows),
                max_rotation_deg=max(r['rotation_deg'] for r in rows), frames=rows)


def refine(pairs, frames, *, f_scale_px=1., max_nfev=150):
    """One bounded solve with a Park initializer. Every pair needs an explicit role.

    frames is keyed by sample ID string. Different target types and subsets of
    observed corners are supported via per-frame XYZ to ray correspondences.
    Only validation statistics consume the held-out frame measurements.
    """
    train, held, explicit = _split(pairs, 0)
    if not explicit or len(train) < 3 or not held:
        raise ValueError('explicit train and validation partitions required')
    if not np.isfinite(f_scale_px) or f_scale_px <= 0 or not 0 < max_nfev <= 500:
        raise ValueError('invalid scale or optimizer budget')
    x = _solve(train)
    y = np.mean([b @ x @ c for _, b, c in train], axis=0)
    y[:3, :3] = _rotation(y[:3, :3])
    initial = np.r_[_pack(x), _pack(y)]
    fn, index = _residuals(train, frames)
    fit = least_squares(fn, initial, loss='soft_l1', f_scale=f_scale_px, max_nfev=max_nfev,
                        x_scale='jac', ftol=1e-12, xtol=1e-12, gtol=1e-10)
    rank = int(np.linalg.matrix_rank(fit.jac))
    if not fit.success or rank < 12 or not np.isfinite(fit.x).all():
        raise ValueError('joint reprojection did not converge to a full-rank solution')
    test, held_index = _residuals(held, frames)
    output = dict(loss='soft_l1', f_scale_px=f_scale_px, nfev=fit.nfev, jacobian_rank=rank,
                  T_ee_camera=_pose(_unpack(fit.x[:6])).tolist(), T_base_target=_pose(_unpack(fit.x[6:])).tolist())
    for label, values in (('park', initial), ('joint', fit.x)):
        output[label] = dict(train=_scores(train, fn, index, values),
                             validation=_scores(held, test, held_index, values))
    return output


def from_export(arm, corners):
    """Use original splits and declared solver settings, no search over candidates."""
    ids = {str(p['id']): p['role'] for p in arm['pairs']}
    frames = {str(p['id']): p for p in corners['pairs']}
    if len(frames) != len(corners['pairs']) or ids != {k: p['role'] for k, p in frames.items()}:
        raise ValueError('pose and corner sample IDs or roles differ')
    if corners.get('loss', 'soft_l1') != 'soft_l1' or corners.get('x_scale', 'jac') != 'jac':
        raise ValueError('unsupported loss or parameter scaling')
    result = refine(arm['pairs'], frames, f_scale_px=corners.get('f_scale', 1.),
                    max_nfev=corners.get('max_nfev', 150))
    if arm.get('T_ee_camera') is not None:
        m, deg = _error(_pose(result['T_ee_camera']), _pose(arm['T_ee_camera']))
        result['archive_difference'] = dict(mm=1000*m, deg=deg)
    return result


if __name__ == '__main__':
    from argparse import ArgumentParser
    from pathlib import Path
    import hashlib
    import json

    command = ArgumentParser(description='Joint eye-in-hand and board fitting. No device access.')
    command.add_argument('index', type=Path)
    command.add_argument('corners', type=Path)
    command.add_argument('output', type=Path)
    command.add_argument('--arm', default='wrist')
    args = command.parse_args()
    index, corner_bytes = args.index.read_bytes(), args.corners.read_bytes()
    data = json.loads(index)
    report = from_export(data['calibration']['arms'][args.arm], json.loads(corner_bytes))
    report.update(robot=data['robot'], arm=args.arm, index_sha256=hashlib.sha256(index).hexdigest(),
                  corners_sha256=hashlib.sha256(corner_bytes).hexdigest())
    with args.output.open('x') as stream:
        json.dump(report, stream, allow_nan=False, indent=2)
