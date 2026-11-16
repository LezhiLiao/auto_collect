from pathlib import Path
import argparse,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--profile',type=Path,required=True);a=p.parse_args();profile=json.loads(a.profile.read_text())
fig=plt.figure(figsize=(12,5))
for i,phase in enumerate(['objects','background'],1):
 ax=fig.add_subplot(1,2,i,projection='3d');f=a.run/phase/'planned_trajectory.json'
 if f.exists():
  plan=json.loads(f.read_text())['waypoints']
  for name in sorted(set(v['view']['target'] for v in plan)):
   points=np.array([v['view']['T_base_camera'] for v in plan if v['view']['target']==name])[:,:3,3]
   ax.scatter(*points.T,label=name)
 for t in profile['targets']:
  if t['phase']==phase:ax.scatter(*t['center_base_m'],marker='x',s=80,color='black')
 ax.set(xlabel='base X (m)',ylabel='base Y (m)',zlabel='base Z (m)',title=phase+' / checked camera endpoints');ax.legend();ax.view_init(elev=30,azim=-70)
fig.tight_layout();fig.savefig(a.run/'planned_views.png',dpi=150)
