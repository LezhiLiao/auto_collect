import ast,json,numpy as np
from pathlib import Path
from types import SimpleNamespace
src=ast.parse(Path('/dev/shm/run_dense_scan.py').read_text());main=next(x for x in src.body if isinstance(x,ast.FunctionDef) and x.name=='main');fn=next(x for x in main.body if isinstance(x,ast.FunctionDef) and x.name=='capture_stable');code=compile(ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[])),'capture_stable_test','exec')
class Motion(Exception):pass
class Clock:
 def __init__(self):self.t=1.
 def monotonic(self):return self.t
 def sleep(self,t):self.t+=t
 def time_ns(self):return int(self.t*1e9)
p=Path('/dev/shm/dense_settle_tests');p.mkdir(exist_ok=True);anchor={'q_rad':[0.]*6,'tcp_base_m_rad':[0.]*6};results=[]
for scenario in ['retry_then_success','persistent_motion','position_drift','never_settles']:
 clock=Clock();calls=[]
 def state(_):return {**anchor,'q_rad':([.01]*6 if scenario=='position_drift' else [0.]*6),'qd_rad_s':([.02]*6 if scenario=='never_settles' else [0.]*6),'tcp_speed_m_rad_s':[0.]*6}
 def capture(*args):
  calls.append(clock.t)
  if scenario=='persistent_motion' or len(calls)<3:raise Motion('exposure speed detected')
 env={'time':clock,'stopfile':p/'STOP','_check_safety':lambda _:None,'_state':state,'r':None,'np':np,'CaptureMotion':Motion,'capture':capture,'a':SimpleNamespace(output=p),'json':json};exec(code,env)
 err=None
 try:env['capture_stable'](0,scenario,anchor)
 except (Motion,TimeoutError) as e:err=type(e).__name__
 if scenario=='retry_then_success':assert err is None and len(calls)==3 and calls[-1]-calls[0]>=4
 if scenario=='persistent_motion':assert err=='Motion' and len(calls)==3
 if scenario=='position_drift':assert err=='Motion' and not calls
 if scenario=='never_settles':assert err=='TimeoutError' and not calls
 results.append({'scenario':scenario,'passed':True,'attempts':len(calls),'exception':err})
Path('/dev/shm/dense_settle_test_results.json').write_text(json.dumps(results,indent=2));print(json.dumps(results))
