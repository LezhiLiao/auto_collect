"""Role-isolated scheduling. No hardware or agent backend loaded on import."""
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED
from pathlib import Path
from threading import Event, Lock
import json
import time
import argparse

ROOT = Path(__file__).resolve().parent
# One physical stage at a time. The second model starts after the empty scan.
GRAPH = {
    'handeye': ('calibration', ()),
    'regions': ('perception', ()),
    'localize': ('perception', ('handeye','regions')),
    'plan_objects': ('planning', ('localize',)),
    'plan_background': ('planning', ('localize',)),
    'plan_lighting': ('planning', ('localize',)),
    'objects': ('capture', ('plan_objects',)),
    'coverage': ('verifier', ('objects',)),
    'object_model': ('reconstruction', ('coverage',)),
    'clearance_event': ('operator', ('coverage',)),
    'background': ('capture', ('clearance_event','plan_background')),
    'background_model': ('reconstruction', ('background',)),
    'lighting': ('capture', ('background','plan_lighting')),
    'light_fit': ('lighting', ('lighting',)),
    'assets': ('reconstruction', ('object_model','background_model')),
    'final': ('verifier', ('assets','light_fit','coverage','object_model','background_model')),
}

def prompt_for(role):
    if role not in {owner for owner, _ in GRAPH.values()} | {'coordinator'}:
        raise ValueError('unknown role')
    return (ROOT/'prompts'/(role+'.md')).read_text(encoding='utf-8').strip()

def request(job, role, step, inputs):
    owner, deps = GRAPH[step]
    if role != owner or set(inputs) != set(deps):
        raise ValueError('wrong role or dependency set')
    return dict(run_id=job['run_id'], robot=job['robot'], role=role, tool=step,
                inputs=inputs, prompt=prompt_for(role), motion_authorized=False)

def run(job, handlers, verify, output):
    """Trusted host supplies bounded callbacks and a separately implemented verifier.

    Callbacks must check cancel and their own phase-bound authorizations. They
    return JSON artifacts. The scheduler does not grant an execution capability.
    """
    if set(handlers) != set(GRAPH) or not job['run_id']:
        raise ValueError('missing or extra stage tools')
    path=Path(output)
    path.mkdir(parents=True,exist_ok=False)
    start=time.monotonic()
    lock=Lock()
    cancel=Event()
    def log(stage,status):
        with lock, (path/'events.jsonl').open('a') as f:
            f.write(json.dumps(dict(stage=stage,status=status,unix=time.time(),
                                    elapsed_s=time.monotonic()-start))+'\n')
    def execute(step,req):
        if cancel.is_set():
            raise InterruptedError(step)
        log(step,'start')
        try:
            result=handlers[step](req,cancel)
            encoded=json.dumps(result,allow_nan=False)
            (path/(step+'.json')).write_text(encoded)
            if verify(step,json.loads(encoded)) is not True:
                raise ValueError('rejected '+step)
            log(step,'passed')
            return json.loads(encoded)
        except BaseException:
            cancel.set()
            log(step,'failed')
            raise
    done,active={},{}
    pending=dict(GRAPH)
    with ThreadPoolExecutor(5) as pool:
        try:
            while active or pending:
                for step,(role,deps) in list(pending.items()):
                    if not cancel.is_set() and all(k in done for k in deps):
                        inputs=json.loads(json.dumps({k:done[k] for k in deps}))
                        req=request(job,role,step,inputs)
                        active[pool.submit(execute,step,req)]=step
                        del pending[step]
                if not active:
                    raise RuntimeError('blocked dependency')
                for f in wait(active,return_when=FIRST_COMPLETED).done:
                    done[active.pop(f)]=f.result()
        finally:
            cancel.set()
    return done

def dry_run(robot,out):
    from planning.planner import DOF
    profile=json.loads((ROOT/'profiles'/(robot+'.json')).read_text())
    if profile['robot']!=robot or profile['dof_per_arm']!=DOF[robot]:
        raise ValueError('profile mismatch')
    def fake(req,cancel):
        return dict(demo=True,step=req['tool'],arm_names=profile['arms'],
                    motion_authorized=False)
    return run(dict(robot=robot,run_id='synthetic'),dict.fromkeys(GRAPH,fake),
               lambda k,r: r['demo'] and r['step']==k,out)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('robot',choices=['ur5e','franka','yuejiang'])
    p.add_argument('--out',required=True)
    a=p.parse_args()
    print('Synthetic dispatch only:',len(dry_run(a.robot,a.out)),'stages')
