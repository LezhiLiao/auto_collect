import json,sys,tempfile,threading,time,unittest,urllib.request,urllib.error
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from http.server import ThreadingHTTPServer
from autocollect.server import Handler,Application
from autocollect.engine import Run
from autocollect.config import load
from autocollect.driver import AgentDriver

class HttpAndWorker(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.server=ThreadingHTTPServer(('127.0.0.1',0),Handler);self.server.app=Application(self.tmp.name,'test-only');self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start();self.url=f'http://127.0.0.1:{self.server.server_port}'
    def tearDown(self):self.server.shutdown();self.server.server_close();self.tmp.cleanup()
    def request(self,path,data=None,auth=True):
        headers={'Content-Type':'application/json'}
        if auth:headers['Authorization']='Bearer test-only'
        req=urllib.request.Request(self.url+path,data=None if data is None else json.dumps(data).encode(),headers=headers)
        with urllib.request.urlopen(req,timeout=5) as r:return json.loads(r.read())
    def test_auth_and_config(self):
        with self.assertRaises(urllib.error.HTTPError):self.request('/api/config',auth=False)
        result=self.request('/api/config');self.assertIn('user:',result['yaml']);self.assertEqual(result['resolved']['planning']['objects']['layers_m'],[.05,.15,.25])
    def test_agent_question_answer_and_stop_handshake(self):
        cfg=load(ROOT/'config.example.yaml');cfg['mode']='real';r=Run(cfg,{},Path(self.tmp.name)/'manual');self.server.app.runs[r.id]=r;result=[]
        def work():
            try:result.append(AgentDriver(r).call('preflight',{}))
            except Exception as e:result.append(e)
        thread=threading.Thread(target=work);thread.start();deadline=time.monotonic()+2
        while not r.tasks and time.monotonic()<deadline:time.sleep(.01)
        task=self.request('/api/agent/next');tid=task['task_id'];self.request(f'/api/agent/tasks/{tid}/event',{'type':'question','id':'fci','title':'FCI ready?'})
        deadline=time.monotonic()+2
        while not r.questions and time.monotonic()<deadline:time.sleep(.01)
        q=r.questions[0];self.request(f'/api/runs/{r.id}/answer',{'question_id':q['id'],'answer':'yes'})
        deadline=time.monotonic()+2;response={}
        while not response.get('answers') and time.monotonic()<deadline:response=self.request(f'/api/agent/tasks/{tid}/heartbeat',{});time.sleep(.01)
        self.assertEqual(response['answers']['fci'],'yes');self.request(f'/api/agent/tasks/{tid}/complete',{'camera_test_passed':True});thread.join(2);self.assertEqual(result,[{'camera_test_passed':True}])
        r.stop();self.assertTrue(r.stop_requested)
    def test_restart_preserves_read_only_state_without_starting_worker(self):
        cfg=load(ROOT/'config.example.yaml');r=Run(cfg,{},Path(self.tmp.name)/'persisted');r.set_state('collecting','objects')
        app=Application(self.tmp.name,'test-only');archived=app.runs['persisted'];self.assertEqual(archived.state,'recovery_required');self.assertEqual(archived.tasks,[])
        with self.assertRaises(ValueError):archived.answer('old','approve')
    def test_events_without_callback_and_closed_task_cancellation(self):
        cfg=load();r=Run(cfg,{},Path(self.tmp.name)/'events');self.server.app.runs[r.id]=r
        t=r.add_task('preflight',{});claimed=self.request('/api/agent/next?run_id=events&kinds=preflight')
        self.assertEqual(claimed['task_id'],t['id'])
        self.request(f"/api/agent/tasks/{t['id']}/event",{'type':'progress','detail':'read existing controller'})
        snap=self.request('/api/runs/events')
        self.assertEqual(snap['activities']['preflight']['detail'],'read existing controller')
        self.assertTrue(any(e['kind']=='worker_event' for e in snap['events']))
        t['status']='failed'
        self.assertTrue(self.request(f"/api/agent/tasks/{t['id']}/heartbeat",{})['cancel_requested'])
        self.request(f"/api/agent/tasks/{t['id']}/event",{'type':'stop_ack','feedback':'test fixture only'})
        self.assertEqual(r.events[-1]['kind'],'stop_ack')

    def test_real_requires_photos(self):
        import yaml
        cfg=load(ROOT/'config.example.yaml');cfg['mode']='real'
        with self.assertRaises(urllib.error.HTTPError):self.request('/api/runs',{'config_yaml':yaml.safe_dump(cfg)})
