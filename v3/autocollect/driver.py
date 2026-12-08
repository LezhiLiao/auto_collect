"""Real IO is performed only by an explicitly attached agent worker. No SSH creation."""
import hashlib,json,time
from pathlib import Path
import numpy as np

class AgentDriver:
    def __init__(self,run):self.run=run
    def call(self,kind,payload,on_event=None):
        task=self.run.add_task(kind,payload)
        try:return self.wait_task(task,kind,on_event)
        except BaseException as exc:
            with self.run.condition:
                task['cancel_requested']=True
                self.run.emit('task_cancel_requested',{'task_id':task['id'],'reason':str(exc),'physical_state':'unknown_until_worker_ack'})
                self.run.condition.notify_all()
            raise
    def wait_task(self,task,kind,on_event):
        last_progress=time.monotonic();motion_until=0.;started=time.monotonic()
        workflow=self.run.cfg['workflow']
        limits={'preflight':workflow.get('startup_max_seconds',60),'configure_control':workflow.get('startup_max_seconds',60),
                'infer_scene':workflow.get('scene_max_seconds',60),'register_scene':workflow.get('scene_max_seconds',60),
                'handeye':workflow.get('handeye_max_seconds',180),'prepare_execution':60,'inspect_background':60,'diagnose_resume':60}
        limit=limits.get(kind)
        if kind in ('preflight','configure_control') and self.run.startup_deadline is not None:
            limit=max(0,min(limit,self.run.startup_deadline-time.monotonic()))

        with self.run.condition:
            while task['status'] not in ('completed','failed'):
                age=time.monotonic()-started
                reason=None
                if task['status']=='queued' and age>workflow.get('task_queue_max_seconds',60):reason='No worker claimed task before queue deadline'
                elif limit is not None and age>limit:reason=f'{kind} exceeded {limit}s stage budget'
                if reason:
                    task['cancel_requested']=True;task.update(status='failed',error=reason)
                    self.run.emit('stage_timeout',{'task_id':task['id'],'kind':kind,'error':reason,'physical_state':'unknown_until_worker_ack'})
                    raise TimeoutError(reason)
                if self.run.stop_requested:
                    task['cancel_requested']=True;self.run.emit('stop_requested',{'task_id':task['id'],'robot_state':'unknown_until_worker_ack'})
                    raise InterruptedError('Stop requested; worker must acknowledge physical stop. No new commands will be scheduled.')
                while task['events']:
                    event=task['events'].pop(0)
                    if event.get('type')=='question':
                        answer=self.run.question(event['title'],'worker_question');task.setdefault('answers',{})[event['id']]=answer
                    if 'committed' in event:last_progress=time.monotonic()
                    if event.get('type')=='motion':motion_until=time.monotonic()+min(float(event.get('expected_seconds',0)),65.)
                    if on_event:on_event(event)
                if kind=='capture' and task['status']=='running' and time.monotonic()-max(last_progress,task.get('claimed_at',last_progress))>self.run.cfg['verifier']['stalled_seconds'] and time.monotonic()>motion_until:
                    task['cancel_requested']=True;raise TimeoutError('Capture progress stalled; stop requested, audit committed prefix before recovery')
                self.run.condition.wait(.25)
                if task['status']=='running' and time.monotonic()-task['heartbeat']>self.run.cfg['verifier']['heartbeat_seconds']:
                    task['cancel_requested']=True;raise TimeoutError('Agent worker heartbeat lost; execution state unknown, no automatic restart')
            while task['events']:
                event=task['events'].pop(0)
                if on_event:on_event(event)
            if task['status']=='failed':raise RuntimeError(task.get('error','Agent task failed'))
            return task['result']

class DemoDriver:
    def __init__(self,run):self.run=run
    def call(self,kind,payload,on_event=None):
        cb=on_event or (lambda e:None)
        if kind=='preflight':
            usable={'serial':'DEMO','stream':'synthetic','mount_hash':'demo','allowed_rect_xyxy':[5,5,635,355],'exclusion_polygons_px':[],'margin_px':4,'intrinsics':{'width':640,'height':360,'fx':230.,'fy':230.,'ppx':320.,'ppy':180.},'established_during':'handeye','calibration_hash':'demo'}
            return {'camera_test_passed':True,'exposure_locked':True,'settings':self.run.cfg['camera'],'usable_view':usable,'geometry_verified':False}
        if kind=='handeye':
            evidence=payload['preflight'];cb({'type':'calibration_ready','usable_view':evidence['usable_view'],'scene':payload['scene']})
            for i in range(3):time.sleep(.03);cb({'type':'progress','calibration_images':i+1})
            return {'status':'passed','usable_view':evidence['usable_view'],'scene':payload['scene']}
        if kind=='inspect_background':return {'status':'passed','scene':payload['expected_scene'],'cleared':True}
        if kind=='prepare_execution':return {'status':'passed','plan_hash':payload['plan']['plan_hash'],'actual_start_checked':True,'entry_path_checked':True,'robot_state':'demo'}
        if kind=='capture':
            import cv2
            plan=payload['plan'];d=Path(payload['directory'])
            for sub in ['wrist/color','wrist/depth','samples']:(d/'scan'/sub).mkdir(parents=True,exist_ok=True)
            count=len(plan['views'])
            for i in range(payload.get('resume_from',0),count):
                if self.run.stop_requested:raise InterruptedError('Demo stopped')
                color=np.zeros((180,320,3),np.uint8);color[:]=[70,55,30];cv2.putText(color,f'DEMO {plan["phase"]} {i+1}',(10,90),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1)
                depth=np.full((180,320),1000,np.uint16);files={}
                for name,folder,a in [('color.png','color',color),('depth.png','depth',depth)]:
                    raw=cv2.imencode('.png',a)[1].tobytes();(d/f'scan/wrist/{folder}/{i:06d}.png').write_bytes(raw);files[name]={'sha256':hashlib.sha256(raw).hexdigest(),'bytes':len(raw)}
                m={'index':i,'plan_sha256':plan['plan_hash'],'synthetic_fixture':True,'files':files,'T_base_camera':plan['views'][i]['T_base_camera']};(d/f'scan/samples/{i:06d}.json').write_text(json.dumps(m))
                cb({'type':'progress','committed':i+1,'expected':count,'view_id':plan['views'][i].get('view_id'),'mode':'demo'});time.sleep(.005)
            return {'status':'completed','parked_idle':True,'committed':count,'plan_hash':plan['plan_hash']}
        raise ValueError('Unknown demo task '+kind)
