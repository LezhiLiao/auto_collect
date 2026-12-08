"""Persistent stage worker. Plugins reuse existing device transports; no built-in SSH.

Each plugin exposes handlers: {task_kind: callable(payload, TaskContext)}.
The worker keeps heartbeats alive while handlers run, serializes device tasks,
allows scene computation to overlap, and never retries an unknown motion result.
"""
import importlib.util
import json
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import urlencode
from urllib.request import Request, urlopen


class API:
    def __init__(self,url,token):self.url=url.rstrip('/');self.token=token
    def call(self,path,body=None):
        request=Request(self.url+path,data=None if body is None else json.dumps(body).encode(),
                        headers={'Authorization':'Bearer '+self.token,'Content-Type':'application/json'})
        with urlopen(request,timeout=3) as response:return json.loads(response.read())


class TaskContext:
    def __init__(self,api,task,shutdown):
        self.api=api;self.task=task;self.shutdown=shutdown;self.cancelled=threading.Event();self.done=threading.Event();self.answers={}
        self.thread=threading.Thread(target=self._heartbeat,daemon=True)
    def _post(self,op,body):
        response=self.api.call('/api/agent/tasks/'+self.task['task_id']+'/'+op,body)
        self.answers.update(response.get('answers',{}))
        if response.get('cancel_requested'):self.cancelled.set()
        return response
    def _heartbeat(self):
        while not self.done.is_set():
            try:self._post('heartbeat',{})
            except Exception:
                # Delivery/physical state is unknown. Tell the handler to stop and
                # stop accepting jobs; do not repeat device commands or reconnect SSH.
                self.cancelled.set();self.shutdown.set();return
            if self.shutdown.is_set():self.cancelled.set()
            self.done.wait(1)
    def emit(self,event):
        try:return self._post('event',event)
        except Exception:
            self.cancelled.set();self.shutdown.set();raise
    def check_cancelled(self):
        if self.cancelled.is_set() or self.shutdown.is_set():raise InterruptedError('Worker cancellation requested; handler must stop its device and report actual feedback')
    def close(self):self.done.set();self.thread.join(timeout=4)


class Worker:
    DEVICE_TASKS={'configure_control','preflight','handeye','prepare_execution','capture','inspect_background','diagnose_resume'}
    def __init__(self,api,handlers,run_id):
        self.api=api;self.handlers=handlers;self.run_id=run_id;self.shutdown=threading.Event();self.device_lock=threading.Lock()
    def execute(self,task):
        ctx=TaskContext(self.api,task,self.shutdown);ctx.thread.start()
        try:
            if task['kind'] in self.DEVICE_TASKS:
                with self.device_lock:
                    ctx.check_cancelled();result=self.handlers[task['kind']](task['payload'],ctx)
            else:
                ctx.check_cancelled();result=self.handlers[task['kind']](task['payload'],ctx)
            ctx._post('complete',result)
        except Exception as exc:
            # Do not invent a stop ACK or attempt generic physical recovery.
            try:ctx._post('fail',{'error':str(exc),'physical_state':'unknown_unless_handler_reported_stop'})
            except Exception:self.shutdown.set()
        finally:ctx.close()
    def run(self):
        with ThreadPoolExecutor(max_workers=3) as pool:
            pending=set()
            try:
                while not self.shutdown.is_set():
                    pending={f for f in pending if not f.done()}
                    if len(pending)<3:
                        query=urlencode({'run_id':self.run_id,'kinds':','.join(self.handlers)})
                        task=self.api.call('/api/agent/next?'+query)
                        if task.get('task_id'):pending.add(pool.submit(self.execute,task));continue
                    self.shutdown.wait(.2)
            finally:self.shutdown.set()


def serve_worker(url,token_file,plugin,run_id,execute=False):
    if not execute:raise ValueError('Worker requires --execute; importing code or testing does not authorize hardware')
    path,factory=plugin.rsplit(':',1);path=Path(path).resolve()
    spec=importlib.util.spec_from_file_location('autocollect_device_worker',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    device=getattr(module,factory)()
    if not isinstance(device.handlers,dict) or not device.handlers:raise ValueError('Plugin must expose a handlers mapping')
    worker=Worker(API(url,Path(token_file).read_text().strip()),device.handlers,run_id)
    try:worker.run()
    except KeyboardInterrupt:worker.shutdown.set()
    finally:
        if hasattr(device,'close'):device.close()
