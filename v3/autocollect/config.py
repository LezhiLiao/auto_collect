from pathlib import Path
import copy, hashlib, json, math
import yaml
ROOT = Path(__file__).resolve().parents[1]

def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()

def expand_request(request, base_dir=None):
    """Compile the small user/options form to the existing v3 runtime contract."""
    if set(request)-{'version','user','options','agent'}:
        raise ValueError('Unknown request section')
    user=request['user'];options=request.get('options',{})
    if set(user)-{'mode','robot_setup','device_profile','control_host','urdf_dir','global_views'}:
        raise ValueError('Unknown user field')
    cfg=yaml.safe_load((ROOT/'config.runtime.example.yaml').read_text())
    profile=user.get('device_profile')
    if profile:
        file=Path(profile).expanduser()
        if not file.is_absolute():file=Path(base_dir or ROOT)/file
        saved=yaml.safe_load(file.read_text())
        if not isinstance(saved,dict) or set(saved)-{'robot','camera'}:raise ValueError('Device profile contains only robot/camera configuration')
        def merge(dst,src):
            for k,v in src.items():
                if isinstance(v,dict) and isinstance(dst.get(k),dict):merge(dst[k],v)
                else:dst[k]=v
        merge(cfg,saved)
    cfg['robot']['validated_speed_rad_s']=cfg['robot'].get('validated_speed_rad_s',cfg['robot']['joint_speed_rad_s'])
    cfg['mode']=user.get('mode','demo');cfg['robot']['setup']=user.get('robot_setup','single')
    for key,section,dest in [('control_host',cfg['robot']['control'],'host'),('urdf_dir',cfg['robot'],'urdf_dir')]:
        if user.get(key) is not None:section[dest]=user[key]
    cfg['inputs']['global_views']=user.get('global_views',[])
    allowed={'objects':{'images','expected_count'},'background':{'images','include','extent','focus_ratio'},'execution':{'target_minutes','joint_speed_rad_s','handeye','require_plan_review'}}
    if set(options)-set(allowed):raise ValueError('Unknown options section')
    for section,values in options.items():
        if set(values)-allowed[section]:raise ValueError('Unknown '+section+' option')
    obj=options.get('objects',{});bg=options.get('background',{});ex=options.get('execution',{})
    cfg['planning']['objects'].update(count=obj.get('images',300),expected_objects=obj.get('expected_count'))
    cfg['planning']['background'].update(count=bg.get('images',300),include=bg.get('include',cfg['planning']['background']['include']),extent=bg.get('extent','auto_from_global_views'))
    ratio=bg.get('focus_ratio',.6)
    if type(ratio) not in (float,int):raise ValueError('focus_ratio must be a number')
    cfg['planning']['background'].update(operation_ratio=ratio,context_ratio=1-ratio)
    minutes=ex.get('target_minutes',30)
    if type(minutes) not in (int,float):raise ValueError('target_minutes must be a number')
    cfg['workflow']['target_seconds']=minutes*60
    cfg['workflow']['handeye_policy']=ex.get('handeye','reuse_or_small_motion')
    cfg['workflow']['require_plan_review']=ex.get('require_plan_review',False)
    cfg['robot']['joint_speed_rad_s']=ex.get('joint_speed_rad_s',.7)
    reserved={'effective_config':'effective_config.json','state':'state.json','events':'events.jsonl'}
    if request.get('agent',reserved)!=reserved:raise ValueError('agent fields are read-only output locations')
    return cfg

def load(path=None, data=None):
    cfg = copy.deepcopy(data if data is not None else yaml.safe_load(Path(path or ROOT/'config.example.yaml').read_text()))
    if isinstance(cfg,dict) and 'user' in cfg:cfg=expand_request(cfg,Path(path).resolve().parent if path else ROOT)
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
    if 'validated_speed_rad_s' in cfg['robot']:
        positive(cfg['robot']['validated_speed_rad_s'],'profile speed ceiling')
        cfg['robot']['joint_speed_rad_s']=min(cfg['robot']['joint_speed_rad_s'],cfg['robot']['validated_speed_rad_s'])
    for k in ['exposure_us','gain','white_balance_k']: positive(cfg['camera'][k], k)
    for k in ['max_white_clip_fraction','max_channel_clip_fraction','min_depth_fraction']:
        if not 0 <= cfg['camera'][k] <= 1: raise ValueError('Camera quality fraction must lie in [0,1]')
    for k in ['stalled_seconds','heartbeat_seconds']: positive(cfg['verifier'][k], k)
    if type(cfg['verifier']['max_checked_resume_attempts']) is not int or cfg['verifier']['max_checked_resume_attempts'] not in (0,1): raise ValueError('Resume budget is zero or one')
    if cfg['robot'].get('setup','single') not in ('single','dual'):raise ValueError('robot.setup must be single or dual')
    if ob.get('expected_objects') is not None and (type(ob['expected_objects']) is not int or ob['expected_objects']<1):raise ValueError('Invalid expected object count')
    if ob.get('coverage_policy')=='balanced':
        kinds=ob['view_types']
        if set(kinds)!={'standard','low_oblique','extreme'} or abs(sum(x['ratio'] for x in kinds.values())-1)>1e-8:raise ValueError('Invalid foreground angle quotas')
        for item in kinds.values():
            positive(item['ratio'],'angle ratio')
            if len(item['tilt_deg'])!=2 or not 0<=item['tilt_deg'][0]<item['tilt_deg'][1]<85 or item['layer_index'] not in (0,1,2):raise ValueError('Invalid angle range/layer')
        if type(ob['azimuth_bins']) is not int or ob['azimuth_bins']<1:raise ValueError('Invalid azimuth bins')
    workflow=cfg['workflow']
    for k in ['target_seconds','startup_max_seconds','scene_max_seconds','handeye_max_seconds','task_queue_max_seconds']:
        if k in workflow:positive(workflow[k],k)
    if workflow.get('startup_max_seconds',60)>60:raise ValueError('Startup maximum is 60 seconds')
    if workflow.get('handeye_policy','reuse_or_small_motion') not in ['reuse_or_small_motion','small_motion']:raise ValueError('Invalid handeye policy')
    if type(workflow['require_plan_review']) is not bool:raise ValueError('require_plan_review must be boolean')
    if 'include' in bg and (not isinstance(bg['include'],list) or not bg['include'] or any(not isinstance(x,str) or not x for x in bg['include'])):raise ValueError('Background include must name regions')
    extent=bg.get('extent','auto_from_global_views')
    if extent!='auto_from_global_views':
        if not isinstance(extent,dict) or extent.get('frame')!='world':raise ValueError('Background extent requires frame: world')
        lo,hi=extent['min_m'],extent['max_m']
        if len(lo)!=3 or len(hi)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in lo+hi) or any(a>=b for a,b in zip(lo,hi)):raise ValueError('Invalid background extent')
    return cfg

def allocate(total, weights):
    """Largest remainder: exact totals, deterministic ties."""
    s = sum(weights); raw = [total*w/s for w in weights]; n = [int(x) for x in raw]
    for i in sorted(range(len(n)), key=lambda i: (-(raw[i]-n[i]), i))[:total-sum(n)]: n[i] += 1
    return n
