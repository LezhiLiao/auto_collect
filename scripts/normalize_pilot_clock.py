"""Preserve legacy pilot's looping timeline values without claiming host timestamps.
This migration does not invent replacement times. Direct frame/pose association remains.
"""
from pathlib import Path
import argparse,json
p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args()
def fix(s):
 if s.get('clock_domain')=='simulation':
  s['clock_domain']='looping_simulation_timeline'
  if 't_host_ns' in s:s['timeline_time_ns']=s.pop('t_host_ns')
 return s
for phase in ['objects','background']:
 root=a.run/phase;f=root/'scan/states.jsonl';rows=[]
 if not f.exists():continue
 originals=[json.loads(line) for line in f.read_text().splitlines()]
 if not any(s.get('clock_domain')=='simulation' for s in originals):continue
 for line in f.read_text().splitlines():
  s=json.loads(line)
  if s.get('clock_domain')=='simulation':
   s=fix(s);s.pop('stationary_since_host_ns',None);s['timing_status']='host timestamps unavailable in this pilot; image/pose associated by stationary stop index'
   s['state_before']=fix(s['state_before']);s['state_after']=fix(s['state_after'])
  rows.append(s)
 f.write_text(''.join(json.dumps(s)+'\n' for s in rows));f=root/'trajectory.json';r=json.loads(f.read_text());r['samples']=[dict(fix(s),sample_index=i) for i,s in enumerate(r['samples'])];r['timing_status']='looping simulator timeline, not host time';f.write_text(json.dumps(r))
 for name in ['wrist','fixed']:
  f=root/'scan'/name/'index.csv';f.write_text(f.read_text().replace('host_ts_ns','timeline_time_ns'))
 f=root/'scan/summary.json';r=json.loads(f.read_text());r['timing_status']='looping timeline; no host exposure timing evidence';f.write_text(json.dumps(r,indent=2))
