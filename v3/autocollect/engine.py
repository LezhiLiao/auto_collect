import concurrent.futures,copy,json,threading,time,uuid
from pathlib import Path
from .config import digest
from .driver import DemoDriver,AgentDriver
from .planner import make_plan,verify_plan,PathVerificationError,repair_final_connections
from .verifier import ProgressGuard,classify,resume_allowed,audit_dataset

class Run:
    def __init__(self,cfg,scene,directory):
        self.cfg=cfg;self.scene=scene;self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=False);self.id=self.directory.name
        self.started_at=time.time();self.finished_at=None;self.stage_started_at=self.started_at;self.last_progress_at=self.started_at
        self.plan_previews={};self.completed_view_ids={};self.activities={};self.startup_deadline=None
        self.condition=threading.Condition(threading.RLock());self.state='created';self.phase=None;self.events=[];self.tasks=[];self.questions=[];self.plans={};self.reports={};self.progress={};self.stop_requested=False
        (self.directory/'config.json').write_text(json.dumps(cfg,indent=2));self.emit('created',{'mode':cfg['mode']})
    def emit(self,kind,data):
        with self.condition:
            self.last_progress_at=time.time()
            event={'seq':len(self.events),'time':time.time(),'kind':kind,'data':data};self.events.append(event)
            with (self.directory/'events.jsonl').open('a') as f:f.write(json.dumps(event,ensure_ascii=False)+'\n')
            self.condition.notify_all()
    def set_state(self,state,phase=None):
        self.state=state;self.phase=phase;self.stage_started_at=time.time()
        if state in ('completed','failed','interrupted'):self.finished_at=self.stage_started_at
        self.emit('state',{'state':state,'phase':phase});self.save()
    def save(self):
        with self.condition:
            d=self.snapshot();p=self.directory/'state.json';tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(d,ensure_ascii=False,indent=2));tmp.replace(p)
    def snapshot(self):
        with self.condition:
            now=time.monotonic();tasks=[]
            for t in self.tasks:
                public={k:v for k,v in t.items() if k not in ['events','heartbeat','payload']}
                public['heartbeat_age_seconds']=max(0,now-t['heartbeat'])
                public['health']=('waiting_worker' if t['status']=='queued' else
                    'lost' if t['status']=='running' and public['heartbeat_age_seconds']>self.cfg['verifier']['heartbeat_seconds'] else
                    'stale' if t['status']=='running' and public['heartbeat_age_seconds']>self.cfg['verifier'].get('gui_stale_seconds',3) else t['status'])
                tasks.append(public)
            now_wall=self.finished_at or time.time();elapsed=now_wall-self.started_at;target=self.cfg['workflow'].get('target_seconds',1800)
            return {'id':self.id,'state':self.state,'phase':self.phase,'mode':self.cfg['mode'],
                    'progress':dict(self.progress),'capture_targets':{p:self.cfg['planning'][p]['count'] for p in ['objects','background']},
                    'completed_view_ids':copy.deepcopy(self.completed_view_ids),
                    'plans':copy.deepcopy(self.plans),'previews':{k:{'revision':v['revision'],'accepted':len(v['views']),'status':v['status']} for k,v in self.plan_previews.items()},
                    'reports':copy.deepcopy(self.reports),'questions':copy.deepcopy(self.questions),'tasks':tasks,
                    'activities':copy.deepcopy(self.activities),'events':copy.deepcopy(self.events[-100:]),
                    'served_at':time.time(),'performance':{'elapsed_seconds':elapsed,'target_seconds':target,'budget_exceeded':elapsed>target,
                    'stage_elapsed_seconds':now_wall-self.stage_started_at,'last_progress_age_seconds':time.time()-self.last_progress_at}}

    def add_task(self,kind,payload):
        with self.condition:
            t={'id':uuid.uuid4().hex,'kind':kind,'payload':payload,'status':'queued','heartbeat':time.monotonic(),'events':[],'cancel_requested':False,'created_at':time.time()};self.tasks.append(t);self.emit('agent_task',{'task_id':t['id'],'kind':kind});return t
    def question(self,title,kind='operator',plan_hash=None):
        with self.condition:
            q={'id':uuid.uuid4().hex,'title':title,'kind':kind,'plan_hash':plan_hash,'answer':None};self.questions.append(q);self.emit('question',q)
            while q['answer'] is None:
                if self.stop_requested:raise InterruptedError('Stop requested while waiting for operator')
                self.condition.wait(.25)
            answer=q['answer'];self.emit('answer',{'id':q['id'],'answer':answer});return answer
    def answer(self,question_id,answer,plan_hash=None):
        with self.condition:
            q=next(q for q in self.questions if q['id']==question_id)
            if q['answer'] is not None:raise ValueError('Question already answered')
            if q['kind']=='plan_review' and q['plan_hash']!=plan_hash:raise ValueError('Review does not match current plan hash')
            q['answer']=str(answer);self.condition.notify_all();self.save()
    def stop(self):
        with self.condition:
            self.stop_requested=True
            for t in self.tasks:
                if t['status'] not in ('completed','failed'):t['cancel_requested']=True
            self.emit('stop_requested',{'physical_state':'await_worker_acknowledgment'});self.condition.notify_all()
    def start(self):
        self.thread=threading.Thread(target=self.pipeline,daemon=True);self.thread.start();return self.thread
    def build(self,phase,scene,usable):
        start=time.monotonic();deadline=start+self.cfg['planning']['max_seconds'];self.emit('planning_started',{'phase':phase,'deadline_seconds':self.cfg['planning']['max_seconds']})
        def preview(data):
            with self.condition:
                self.plan_previews[phase]=dict(data,revision=data['accepted'])
                self.emit('planning_progress',{k:v for k,v in data.items() if k not in ['views','scene']})
        snapshot=copy.deepcopy(self.cfg);plan=make_plan(snapshot,scene,usable,phase,deadline,on_progress=preview);cache={}
        try:report=verify_plan(plan,snapshot,deadline=deadline,_cache=cache)
        except PathVerificationError as e:
            plan=repair_final_connections(plan,snapshot,e.errors,deadline);report=verify_plan(plan,snapshot,deadline=deadline,_cache=cache)
        self.plans[phase]=plan;self.reports[phase]=report
        (self.directory/f'{phase}_plan.json').write_text(json.dumps(plan,indent=2));(self.directory/f'{phase}_verifier.json').write_text(json.dumps(report,indent=2));self.emit('plan_ready',{'phase':phase,'plan_hash':plan['plan_hash'],'seconds':time.monotonic()-start});self.save();return plan
    def review(self,phase,plan):
        if self.cfg['workflow']['require_plan_review']:
            self.set_state('awaiting_review',phase);answer=self.question(f'检查{phase}轨迹：{len(plan["views"])}个观测点，核验通过。批准此版本？','plan_review',plan['plan_hash'])
            if answer.lower() not in ['yes','approve','批准','同意']:raise InterruptedError('Plan not approved')
    def capture(self,driver,phase,plan):
        ready=driver.call('prepare_execution',{'plan':plan,'verifier':self.reports[phase],'limits':self.cfg['robot']})
        if ready.get('status')!='passed' or ready.get('plan_hash')!=plan['plan_hash'] or not ready.get('actual_start_checked') or not ready.get('entry_path_checked'):raise ValueError('Fresh actual-start/entry check missing')
        self.set_state('collecting',phase);attempt=0;resume=0;guard=ProgressGuard(self.cfg)
        def progress(e):
            guard.update(e)
            if e.get('committed',0)>plan['expected_count']:raise ValueError('Capture count exceeded plan')
            self.progress[phase]=guard.committed
            if e.get('view_id'):
                ids=self.completed_view_ids.setdefault(phase,[])
                if e['view_id'] not in {v.get('view_id') for v in plan['views']}:raise ValueError('Unknown committed view_id')
                if e['view_id'] not in ids:ids.append(e['view_id'])
            self.emit('capture_progress',dict(e,phase=phase))
        while True:
            result=driver.call('capture',{'plan':plan,'directory':str(self.directory/phase),'resume_from':resume,'preparation':ready,'camera':self.cfg['camera'],'capture':self.cfg.get('capture',{})},progress)
            if result.get('status')=='completed':break
            diagnosis=classify(result.get('error','Unknown capture interruption'),self.cfg);self.emit('interruption',dict(diagnosis,phase=phase));self.set_state('interrupted',phase)
            if diagnosis['physical_attention_required']:
                answer=self.question('采集已中断，可能存在接触或线缆拉拽。请检查现场并调整，确认问题排除后回答“已调整”。不自动解除机器人保护。')
                if answer not in ['已调整','fixed','yes']:raise InterruptedError('Physical issue unresolved')
            evidence=driver.call('diagnose_resume',{'phase':phase,'plan_hash':plan['plan_hash'],'interruption':result,'required_evidence':['prefix_audited','fresh_robot_idle','recovery_path_verified','dependencies_match','physical_issue_cleared']})
            if not resume_allowed(evidence,plan['plan_hash'],attempt,self.cfg['verifier']['max_checked_resume_attempts']):raise RuntimeError('Checked recovery not permitted; inspect evidence before another attempt')
            resume=evidence['committed'];attempt+=1;self.set_state('collecting',phase)
        if result.get('committed')!=plan['expected_count'] or result.get('plan_hash')!=plan['plan_hash'] or result.get('parked_idle') is not True:raise ValueError('Incomplete capture or parking evidence')
        if self.cfg['mode']=='real':
            import numpy as np
            final=result.get('final_state',{})
            if not np.isfinite(np.array(final.get('q',[]))).all() or not np.isfinite(np.array(final.get('dq',[]))).all():raise ValueError('Nonfinite final parked state')
            if final.get('robot_mode')!='RobotMode.Idle' or final.get('current_errors')!='[]' or max(abs(np.array(final.get('q',[]))-plan['park_q']))>.003 or max(abs(np.array(final.get('dq',[1]))))>.005:raise ValueError('Fresh parked state evidence missing')
        report=audit_dataset(self.directory/phase,plan['expected_count'],self.cfg['mode'],plan['plan_hash'],plan);self.reports[phase+'_dataset']=report;self.emit('capture_audited',{'phase':phase,'count':report['count']});return result
    def pipeline(self):
        driver=DemoDriver(self) if self.cfg['mode']=='demo' else AgentDriver(self);pool=concurrent.futures.ThreadPoolExecutor(max_workers=3);object_future=None;scene_future=None
        try:
            if self.cfg['mode']=='real' and self.scene.get('inference_pending'):
                self.emit('scene_inference_started',{'overlap':'preflight_and_handeye'})
                scene_future=pool.submit(driver.call,'infer_scene',{'global_views':self.cfg['inputs']['global_views'],'config':copy.deepcopy(self.cfg),
                                             'quality':'coarse_proxy','background_scope':self.cfg['planning']['background']})
            self.startup_deadline=time.monotonic()+self.cfg['workflow'].get('startup_max_seconds',60)
            if self.cfg['mode']=='real' and self.cfg['robot']['control']['mode']=='managed_scripts':
                self.set_state('control_setup');setup=driver.call('configure_control',{'config':self.cfg,'require_existing_transport':True,'no_robot_motion':True})
                if setup.get('status')!='passed' or not setup.get('script_hashes'):raise ValueError('Managed control setup requires reviewed script artifacts and hashes')
                self.apply_robot_update(setup.get('robot_update',{}))
            self.set_state('preflight');pre=driver.call('preflight',{'config':self.cfg,'scene':self.scene,'global_views':self.cfg['inputs']['global_views']})
            self.apply_robot_update(pre.get('robot_update',{}));self.apply_camera_update(pre.get('camera_update',{}))
            if self.cfg['mode']=='real':
                from .camera import validate_locked_settings
                validate_locked_settings(pre.get('readback',{}),self.cfg['camera'])
                if pre.get('camera_test_report',{}).get('status')!='passed':raise ValueError('Saved camera exposure-test report missing')
            if not pre.get('camera_test_passed') or not pre.get('exposure_locked'):raise ValueError('Camera exposure/gain/WB preflight not passed and locked')
            if self.cfg['mode']=='real' and not pre.get('geometry_verified'):raise ValueError('Actual robot/gripper/camera geometry not verified')
            self.set_state('handeye')
            def calibration_event(e):
                nonlocal object_future
                self.apply_robot_update(e.get('robot_update',{}));self.emit('handeye_progress',e)
                if e.get('type')=='calibration_ready' and e.get('scene',{}).get('objects') and (self.cfg['mode']=='demo' or e.get('scene',{}).get('registered')) and object_future is None and self.cfg['workflow']['overlap_object_planning_with_handeye']:
                    usable=e['usable_view'];scene=e['scene'];self.validate_usable(usable);self.cfg['camera']['usable_view']=copy.deepcopy(usable);object_future=pool.submit(self.build,'objects',scene,usable)
            cal=driver.call('handeye',{'preflight':pre,'scene':self.scene,'config':copy.deepcopy(self.cfg),'scene_inference_parallel':scene_future is not None},calibration_event)
            if cal.get('status')!='passed':raise ValueError('Hand-eye validation failed')
            if scene_future is not None:
                inferred=scene_future.result()['scene']
                for key in ['objects','operation_regions','context_regions','table','keepouts']:
                    if key not in inferred:raise ValueError('Agent scene inference missing '+key)
                if not cal.get('scene',{}).get('registered') or not cal.get('scene',{}).get('objects'):
                    if inferred.get('registered'):cal['scene']=inferred
                    else:
                        registered=driver.call('register_scene',{'scene':inferred,'calibration':cal,'config':self.cfg})
                        cal['scene']=registered['scene']
                self.emit('scene_registered',{'objects':len(cal['scene']['objects'])})
            self.apply_robot_update(cal.get('robot_update',{}));usable=cal['usable_view'];scene=cal['scene'];self.validate_usable(usable);self.cfg['camera']['usable_view']=copy.deepcopy(usable);(self.directory/'effective_config.json').write_text(json.dumps(self.cfg,indent=2))
            if self.cfg['mode']=='real' and not scene.get('registered'):raise ValueError('Current scene registration required')
            if object_future is None:object_future=pool.submit(self.build,'objects',scene,usable)
            objects=object_future.result()
            if objects['binding']['config']!=digest(self.cfg) or objects['binding']['scene']!=digest(scene) or objects['binding']['usable_view']!=digest(usable):objects=self.build('objects',scene,usable)
            self.review('objects',objects)
            cleared=copy.deepcopy(scene);cleared['objects']=[];cleared['phase']='background'
            background_future=pool.submit(self.build,'background',cleared,usable) if self.cfg['workflow']['overlap_background_planning_with_objects'] else None
            self.capture(driver,'objects',objects)
            self.set_state('awaiting_clearance','background');answer=self.question('物体采集完成并已停靠。请移走目标物体，保持桌面和固定背景不变，完成后确认清场。','clearance')
            if answer.lower() not in ['yes','cleared','已清场','确认']:raise InterruptedError('Background clearing not confirmed')
            inspected=driver.call('inspect_background',{'expected_scene':cleared,'usable_view':usable})
            if not inspected.get('cleared') or inspected.get('status')!='passed':raise ValueError('Fresh cleared-scene inspection failed')
            current=inspected['scene'];background=background_future.result() if background_future else self.build('background',current,usable)
            if background['binding']['scene']!=digest(current):background=self.build('background',current,usable)
            self.review('background',background);self.capture(driver,'background',background);self.set_state('completed')
        except Exception as exc:
            self.emit('error',{'message':str(exc),'physical_state':'unknown_unless_worker_reported_stopped','mode':self.cfg['mode']});self.set_state('interrupted' if isinstance(exc,InterruptedError) else 'failed',self.phase)
        finally:pool.shutdown(wait=False,cancel_futures=True);self.save()
    def apply_camera_update(self,update):
        allowed={'exposure_us','gain','white_balance_k','auto_exposure','auto_white_balance'}
        if set(update)-allowed:raise ValueError('Worker attempted to change camera quality policy')
        self.cfg['camera'].update(copy.deepcopy(update))
    def apply_robot_update(self,update):
        allowed={'adapter','initial_q','T_flange_camera','model_evidence','urdf_dir','urdf_file','base_link','flange_link','active_joints','gripper_links','fixed_joint_positions','tool_components','mesh_packages','srdf_file','assembly_clearances','geometry_root','controller_joint_limits'}
        if set(update)-allowed:raise ValueError('Worker attempted to change non-model controls')
        self.cfg['robot'].update(copy.deepcopy(update))
        (self.directory/'effective_config.json').write_text(json.dumps(self.cfg,indent=2))
    def validate_usable(self,v):
        for k in ['serial','stream','mount_hash','allowed_rect_xyxy','intrinsics','calibration_hash']:
            if k not in v:raise ValueError('Hand-eye usable camera view missing '+k)
        if v.get('established_during')!='handeye':raise ValueError('Usable camera view must be established during hand-eye validation')
