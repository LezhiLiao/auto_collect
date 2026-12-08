"""Local-first GUI and authenticated agent event bridge; never starts SSH or robot SDKs."""
import argparse,base64,hmac,json,secrets,threading,time,uuid
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit,parse_qs
import yaml
from .config import ROOT,load
from .engine import Run

class ArchivedRun:
    """Read-only persisted view. Never recreates a worker or hardware action after restart."""
    def __init__(self,directory):
        self.directory=Path(directory);self.id=self.directory.name;self.data=json.loads((self.directory/'state.json').read_text());self.cfg=json.loads((self.directory/'config.json').read_text());self.state=self.data['state'];self.tasks=[];self.plans=self.data.get('plans',{});self.condition=threading.Condition(threading.RLock())
        if self.state not in ['completed','failed','interrupted']:
            self.state='recovery_required';self.data['state']=self.state;self.data['restart_notice']='Execution state must be checked by agent; no automatic restart'
        self.data['archived']=True;self.data['questions']=[]
    def snapshot(self):return dict(self.data)
    def stop(self):raise ValueError('Archived job: inspect the actual worker and robot; no control transport was restored')
    def answer(self,*args):raise ValueError('Archived question cannot authorize new hardware work; create an inspected recovery job')

class Application:
    def __init__(self,data,token):
        self.data=Path(data).resolve();self.data.mkdir(parents=True,exist_ok=True);self.token=token;self.runs={};self.lock=threading.RLock()
        for state in self.data.glob('*/state.json'):
            try:r=ArchivedRun(state.parent);self.runs[r.id]=r
            except (ValueError,KeyError,FileNotFoundError):continue
    def create(self,body):
        cfg=load(data=yaml.safe_load(body['config_yaml']))
        override=body.get('overrides',{});cfg['mode']=override.get('mode',cfg['mode']);cfg['robot']['control']['mode']=override.get('control_mode',cfg['robot']['control']['mode']);cfg['robot']['control']['host']=override.get('control_host',cfg['robot']['control']['host']);cfg['robot']['joint_speed_rad_s']=float(override.get('speed',cfg['robot']['joint_speed_rad_s']));cfg['robot']['setup']=override.get('robot_setup',cfg['robot'].get('setup','single'))
        for phase,key in [('objects','object_images'),('background','background_images')]:
            if key in override:cfg['planning'][phase]['count']=override[key]
        if 'focus_ratio' in override:
            cfg['planning']['background']['operation_ratio']=override['focus_ratio'];cfg['planning']['background']['context_ratio']=1-override['focus_ratio']
        if 'background_include' in override:cfg['planning']['background']['include']=override['background_include']
        if 'target_minutes' in override:cfg['workflow']['target_seconds']=override['target_minutes']*60
        cfg=load(data=cfg);scene=body.get('scene')
        if scene is None:
            scene=({'objects':[],'operation_regions':[],'context_regions':[],'table':{},'keepouts':[],'inference_pending':True} if cfg['mode']=='real' else json.loads((ROOT/'examples/scene.json').read_text()))
        for k in ['objects','operation_regions','context_regions','table','keepouts']:
            if k not in scene:raise ValueError('Scene artifact missing '+k)
        identifier=time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8];directory=self.data/identifier
        run=Run(cfg,scene,directory);photos=body.get('global_photos',[])
        if cfg['mode']=='real' and len(photos)!=2:raise ValueError('Provide two directed global photos')
        inputs=[]
        for i,p in enumerate(photos):
            if p['direction'] not in ['+X','-X','+Y','-Y']:raise ValueError('Global view direction invalid')
            raw=base64.b64decode(p['data'],validate=True)
            if len(raw)>12*1024*1024 or not (raw.startswith(b'\x89PNG\r\n\x1a\n') or raw.startswith(b'\xff\xd8\xff')):raise ValueError('Photo must be PNG/JPEG, at most12MiB')
            dest=directory/f'global_{i}.image';dest.write_bytes(raw);inputs.append({'path':str(dest),'look_direction_base':p['direction']})
        if inputs:cfg['inputs']['global_views']=inputs
        (directory/'config.json').write_text(json.dumps(cfg,indent=2));self.runs[identifier]=run;run.start();return run
    def task(self,task_id):
        for run in list(self.runs.values()):
            for t in run.tasks:
                if t['id']==task_id:return run,t
        raise KeyError('Unknown task')

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def send(self,status,data,typ='application/json'):
        raw=json.dumps(data,ensure_ascii=False).encode() if typ=='application/json' else data
        self.send_response(status);self.send_header('Content-Type',typ);self.send_header('Content-Length',str(len(raw)));self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(raw)
    def authenticated(self):return hmac.compare_digest(self.headers.get('Authorization',''),'Bearer '+self.server.app.token)
    def do_GET(self):
        path=urlsplit(self.path).path;app=self.server.app
        if path in ['/','/app.js','/style.css']:
            name='index.html' if path=='/' else path[1:];typ={'index.html':'text/html; charset=utf-8','app.js':'text/javascript','style.css':'text/css'}[name];return self.send(200,(ROOT/'web'/name).read_bytes(),typ)
        if not self.authenticated():return self.send(401,{'error':'Enter access token'})
        try:
            if path=='/api/config':return self.send(200,{'yaml':(ROOT/'config.example.yaml').read_text(),'resolved':load()})
            if path=='/api/runs':return self.send(200,{'runs':[{'id':r.id,'state':r.state,'mode':r.cfg['mode']} for r in app.runs.values()]})
            if path=='/api/agent/next':
                with app.lock:
                    query=parse_qs(urlsplit(self.path).query);wanted=query.get('run_id',[None])[0];kinds=query.get('kinds',[''])[0].split(',')
                    for run in list(app.runs.values()):
                        if wanted and run.id!=wanted:continue
                        if getattr(run,'stop_requested',False):continue
                        with run.condition:
                            for t in run.tasks:
                                if t['status']=='queued' and (kinds==[''] or t['kind'] in kinds):
                                    t['status']='running';t['heartbeat']=time.monotonic();t['claimed_at']=t['heartbeat'];return self.send(200,{'run_id':run.id,'task_id':t['id'],'kind':t['kind'],'payload':t['payload'],'cancel_requested':t['cancel_requested'],'mode':run.cfg['mode']})
                return self.send(200,{'task':None})
            parts=path.split('/')
            if len(parts)>=4 and parts[1:3]==['api','runs']:
                run=app.runs[parts[3]]
                if len(parts)==6 and parts[4]=='plan':return self.send(200,run.plans.get(parts[5]) or getattr(run,'plan_previews',{})[parts[5]])
                d=run.snapshot();d['plans']={k:{'plan_hash':p['plan_hash'],'expected_count':p['expected_count'],'elapsed_seconds':p['elapsed_seconds']} for k,p in run.plans.items()};return self.send(200,d)
            return self.send(404,{'error':'Not found'})
        except (KeyError,ValueError) as e:return self.send(400,{'error':str(e)})
    def do_POST(self):
        if not self.authenticated():return self.send(401,{'error':'Unauthorized'})
        try:
            n=int(self.headers.get('Content-Length',0))
            if not 0<n<=34*1024*1024:raise ValueError('Invalid request size')
            body=json.loads(self.rfile.read(n));path=urlsplit(self.path).path;app=self.server.app;parts=path.split('/')
            if path=='/api/config/resolve':return self.send(200,{'resolved':load(data=yaml.safe_load(body['config_yaml']))})
            if path=='/api/runs':return self.send(201,{'id':app.create(body).id})
            if len(parts)==5 and parts[1:3]==['api','runs']:
                run=app.runs[parts[3]]
                if parts[4]=='answer':run.answer(body['question_id'],body['answer'],body.get('plan_hash'))
                elif parts[4]=='stop':run.stop()
                else:raise ValueError('Unknown action')
                return self.send(200,{'ok':True})
            if len(parts)==6 and parts[1:4]==['api','agent','tasks']:
                run,t=app.task(parts[4])
                with run.condition:
                    if t['status'] not in ['queued','running']:
                        if parts[5]=='heartbeat':return self.send(200,{'ok':True,'cancel_requested':True,'status':t['status']})
                        if parts[5]=='event' and body.get('type')=='stop_ack':
                            run.emit('stop_ack',{'task_id':t['id'],'evidence':body});run.save();return self.send(200,{'ok':True,'cancel_requested':True})
                        raise ValueError('Task is already closed')
                    t['heartbeat']=time.monotonic()
                    if parts[5]=='event':
                        t['events'].append(body)
                        run.activities[t['kind']]=dict(body,task_id=t['id'],updated_at=time.time())
                        run.emit('worker_event',{'task_id':t['id'],'kind':t['kind'],'event':body})
                    elif parts[5]=='complete':
                        t.update(status='completed',result=body);run.emit('agent_task_completed',{'task_id':t['id'],'kind':t['kind']})
                    elif parts[5]=='fail':t.update(status='failed',error=body['error'])
                    elif parts[5]!='heartbeat':raise ValueError('Unknown task operation')
                    run.condition.notify_all();return self.send(200,{'ok':True,'cancel_requested':t['cancel_requested'],'answers':t.get('answers',{})})
            return self.send(404,{'error':'Not found'})
        except (ValueError,KeyError,TypeError) as e:return self.send(400,{'error':str(e)})

def serve(host='127.0.0.1',port=8765,data=None,token_file=None):
    data=Path(data or ROOT/'runs');data.mkdir(parents=True,exist_ok=True);token_file=Path(token_file or data/'access.token')
    if token_file.exists():token=token_file.read_text().strip()
    else:token=secrets.token_urlsafe(32);token_file.write_text(token);token_file.chmod(0o600)
    server=ThreadingHTTPServer((host,port),Handler);server.app=Application(data,token)
    print(f'AutoCollect v3 listening at http://{host}:{port}; access token file: {token_file.resolve()}',flush=True)
    print('Default config runs a DEMO. Real mode waits for an authenticated agent worker; it never starts device connections itself.',flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:
        for run in server.app.runs.values():
            if run.state not in ['completed','failed','interrupted']:run.stop()
        server.server_close()
