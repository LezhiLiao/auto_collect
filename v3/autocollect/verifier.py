"""Collection supervision is separate from numerical trajectory verification."""
import hashlib, json, time
from pathlib import Path
import numpy as np

def classify(error, cfg):
    message=str(error).lower()
    physical=any(x.lower() in message for x in cfg['verifier']['physical_error_keywords'])
    return {'physical_attention_required':physical,'message':str(error),'action':'ask_operator_inspect_cable_contact' if physical else 'audit_committed_prefix_and_actual_start','automatic_fault_clear':False}

class ProgressGuard:
    def __init__(self,cfg):self.cfg=cfg;self.last_heartbeat=time.monotonic();self.last_progress=self.last_heartbeat;self.committed=0
    def update(self,event):
        self.last_heartbeat=time.monotonic()
        if 'committed' in event:
            n=event['committed']
            if type(n) is not int or n<self.committed:raise ValueError('Committed capture count went backwards')
            if n>self.committed:self.committed=n;self.last_progress=self.last_heartbeat
    def check(self,motion_in_progress=False):
        now=time.monotonic()
        if now-self.last_heartbeat>self.cfg['verifier']['heartbeat_seconds']:return 'Worker heartbeat missing; robot state unknown'
        if now-self.last_progress>self.cfg['verifier']['stalled_seconds'] and not motion_in_progress:return 'Capture progress stalled'
        return None

def resume_allowed(evidence,plan_hash,attempt,max_attempts=1):
    required=['prefix_audited','fresh_robot_idle','recovery_path_verified','dependencies_match','physical_issue_cleared']
    return attempt<max_attempts and evidence.get('plan_hash')==plan_hash and all(evidence.get(k) is True for k in required)

def audit_dataset(directory, count, mode, plan_hash,plan=None):
    import cv2
    directory=Path(directory);files={};last={};partials=[]
    if mode=='real' and plan is None:raise ValueError('Real audit requires the verified phase plan')
    for sub,ext in [('wrist/color','png'),('wrist/depth','png'),('samples','json')]:
        if len(list((directory/'scan'/sub).glob('*.'+ext)))!=count:raise ValueError('Dataset count mismatch: '+sub)
    for i in range(count):
        m=json.loads((directory/f'scan/samples/{i:06d}.json').read_text())
        if m['index']!=i or m['plan_sha256']!=plan_hash:raise ValueError('Capture plan/index mismatch')
        if mode=='real' and m.get('synthetic_fixture'):raise ValueError('Synthetic frames forbidden in real dataset')
        for name,folder,dtype in [('color.png','color',np.uint8),('depth.png','depth',np.uint16)]:
            f=directory/f'scan/wrist/{folder}/{i:06d}.png';raw=f.read_bytes();h=hashlib.sha256(raw).hexdigest()
            if h!=m['files'][name]['sha256']:raise ValueError('Image hash mismatch')
            image=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_UNCHANGED)
            if image is None or image.dtype!=dtype or (folder=='color' and (image.ndim!=3 or image.shape[2]!=3)) or (folder=='depth' and image.ndim!=2):raise ValueError('Invalid PNG format')
            files[str(f.relative_to(directory))]=h
        if mode=='real':
            if m.get('aligned_depth') is not False:raise ValueError('Expected native, unaligned depth')
            s=m['robot_before'];after=m['robot_after'];q=np.array(s['q'])
            for state in [s,after]:
                for field in ['q','dq','O_T_EE','F_T_EE']:
                    if not np.isfinite(np.array(state[field])).all():raise ValueError('Nonfinite measured state')
                for field in ['joint_contact','cartesian_contact','joint_collision','cartesian_collision']:
                    if any(state[field]):raise ValueError('Physical contact/collision recorded at capture')
            if max(abs(q-np.array(plan['views'][i]['q'])))>.003:raise ValueError('Measured pose differs from planned capture')
            if s['robot_mode']!='RobotMode.Idle' or after['robot_mode']!='RobotMode.Idle' or s['current_errors']!='[]' or after['current_errors']!='[]':raise ValueError('Capture robot not healthy Idle')
            if max(abs(np.array(s['dq'])))>.005 or max(abs(np.array(after['dq'])))>.005 or max(abs(q-after['q']))>.001:raise ValueError('Capture was not stationary')
            C=np.array(s['O_T_EE']).reshape(4,4,order='F')@np.linalg.inv(np.array(s['F_T_EE']).reshape(4,4,order='F'))@np.array(m['T_flange_color_camera'])
            if not np.isfinite(C).all() or not np.isfinite(np.array(m['T_base_camera'])).all() or np.max(abs(C-np.array(m['T_base_camera'])))>1e-7:raise ValueError('Measured camera pose mismatch')
            session=m.get('robot_session','default');t=s['robot_time_s']
            if session in last and t<=last[session]:raise ValueError('Non-monotonic capture timestamps')
            last[session]=t
        if m.get('quality',{}).get('warnings'):partials.append(i)
    if mode=='real':
        segment_dir=directory/'scan/segments';commands=plan['commands']
        if len(list(segment_dir.glob('*.json')))!=len(commands):raise ValueError('Motion telemetry count differs from verified trajectory')
        for ci,command in enumerate(commands):
            d=json.loads((segment_dir/f'{ci:06d}.json').read_text());a=np.array(command['start_q']);b=np.array(command['target_q']);delta=b-a;norm=float(delta@delta)
            if d['command_index']!=ci or d['plan_sha256']!=plan_hash or not d.get('state_samples'):raise ValueError('Segment telemetry binding missing')
            for state in d['state_samples']+[d['final_state']]:
                q=np.array(state['q']);dq=np.array(state['dq']);qd=np.array(state['q_d'])
                if not np.isfinite([q,dq,qd]).all() or state['current_errors']!='[]' or state['robot_mode'] not in ['RobotMode.Idle','RobotMode.Move']:raise ValueError('Invalid motion state')
                if any(any(state[f]) for f in ['joint_contact','cartesian_contact','joint_collision','cartesian_collision']):raise ValueError('Physical motion fault')
                if max(abs(dq))>command['speed_rad_s']+.03 or max(abs(q-qd))>.005:raise ValueError('Speed/tracking guard failed')
                for v in [q,qd]:
                    t=0. if norm<1e-12 else np.clip(float((v-a)@delta)/norm,0,1)
                    if max(abs(v-(a+t*delta)))>.005:raise ValueError('Actual motion left checked connector')
            final=d['final_state']
            if final['robot_mode']!='RobotMode.Idle' or max(abs(np.array(final['q'])-b))>.003 or max(abs(np.array(final['dq'])))>.005:raise ValueError('Segment final state not settled')
    report={'status':'passed','count':count,'mode':mode,'plan_hash':plan_hash,'partial_depth_indices':partials,'files':files}
    (directory/'audit.json').write_text(json.dumps(report,indent=2));return report
