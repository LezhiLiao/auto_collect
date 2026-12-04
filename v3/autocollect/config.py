from pathlib import Path
import copy, hashlib, json, math
import yaml
ROOT = Path(__file__).resolve().parents[1]

def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()

def load(path=None, data=None):
    cfg = copy.deepcopy(data if data is not None else yaml.safe_load(Path(path or ROOT/'config.example.yaml').read_text()))
    if not isinstance(cfg, dict) or cfg.get('version') != 3:
        raise ValueError('Expected a v3 config mapping')
    if cfg.get('mode') not in ('demo', 'real'):
        raise ValueError('mode must be demo or real')
    if cfg['robot']['control']['mode'] not in ('provided_controller','managed_scripts'): raise ValueError('Choose provided_controller or managed_scripts')
    if cfg['robot']['control'].get('transport_policy')!='existing_session_only': raise ValueError('Reuse existing device transports; no automatic reconnect')
    p = cfg['planning']; bg = p['background']; ob = p['objects']
    def positive(v, name):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
            raise ValueError(f'{name} must be finite and positive')
    for phase in ('objects', 'background'):
        n = p[phase]['count']
        if type(n) is not int or not 1 <= n <= 10000: raise ValueError('capture count must be an integer in 1..10000')
    if len(ob['layers_m']) != 3 or sorted(ob['layers_m']) != ob['layers_m'] or len(set(ob['layers_m'])) != 3:
        raise ValueError('objects requires three increasing, distinct gripper-clearance layers')
    for x in ob['layers_m']: positive(x, 'layer')
    if ob['height_reference'] != 'gripper_collision_lowest_z_minus_object_top_z': raise ValueError('Ambiguous height reference')
    if len(ob['layer_weights']) != 3 or any(x <= 0 for x in ob['layer_weights']): raise ValueError('Three positive layer weights required')
    ratios = [bg['operation_ratio'], bg['context_ratio']]
    if any(not math.isfinite(x) or x <= 0 for x in ratios) or abs(sum(ratios)-1) > 1e-8:
        raise ValueError('Background operation/context ratios must be positive and sum to 1')
    vt = bg['view_types']
    if set(vt) != {'high_global', 'low_detail', 'extreme'} or any(x <= 0 for x in vt.values()) or abs(sum(vt.values())-1) > 1e-8:
        raise ValueError('Background must include high_global, low_detail and extreme weights summing to 1')
    for k in vt:
        positive(bg['height_m'][k], 'background height')
        if not 0 <= bg['tilt_from_vertical_deg'][k] < 85: raise ValueError('View tilt must lie in [0,85) degrees')
    for k in ['target_seconds','max_seconds','position_tolerance_m','orientation_tolerance_deg','height_tolerance_m','min_scaled_sigma','dense_step_rad']:
        positive(p[k], k)
    if p['target_seconds'] > p['max_seconds'] or p['max_seconds'] > 300: raise ValueError('Planning budget must be <=300s, target<=max')
    if p['max_ik_seeds'] not in (1, 2): raise ValueError('Use one or two IK seeds')
    if not 0 <= p['local_repair_attempts'] <= 100: raise ValueError('Invalid repair budget')
    positive(cfg['robot']['joint_speed_rad_s'], 'joint speed')
    for k in ['acceleration_rad_s2','jerk_rad_s3']: positive(cfg['robot'][k], k)
    if cfg['robot']['joint_speed_rad_s'] > .7: raise ValueError('Current validated speed ceiling is 0.7rad/s')
    for k in ['exposure_us','gain','white_balance_k']: positive(cfg['camera'][k], k)
    for k in ['max_white_clip_fraction','max_channel_clip_fraction','min_depth_fraction']:
        if not 0 <= cfg['camera'][k] <= 1: raise ValueError('Camera quality fraction must lie in [0,1]')
    for k in ['stalled_seconds','heartbeat_seconds']: positive(cfg['verifier'][k], k)
    if type(cfg['verifier']['max_checked_resume_attempts']) is not int or cfg['verifier']['max_checked_resume_attempts'] not in (0,1): raise ValueError('Resume budget is zero or one')
    return cfg

def allocate(total, weights):
    """Largest remainder: exact totals, deterministic ties."""
    s = sum(weights); raw = [total*w/s for w in weights]; n = [int(x) for x in raw]
    for i in sorted(range(len(n)), key=lambda i: (-(raw[i]-n[i]), i))[:total-sum(n)]: n[i] += 1
    return n
