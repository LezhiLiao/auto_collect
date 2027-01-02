"""Untimed scan order experiment. Fixed endpoints, fixed stops, separate arms.

This surrogate uses the maximum joint displacement for a simultaneous joint
move. It is not an execution-time prediction, IK solution or collision test.
There is no joint wrapping, device API or live plan output here.
"""
import argparse, csv, json, time
from pathlib import Path
import numpy as np

def objective(cost,path):
    e=cost[path[:-1],path[1:]]
    return float(e.sum()),float(e.max(initial=0))

def order(q):
    q=np.asarray(q,float)
    if q.ndim!=2 or not len(q) or not np.isfinite(q).all():raise ValueError('invalid joint array')
    cost=np.max(np.abs(q[:,None]-q[None]),axis=2)
    n=len(q)
    start=np.arange(n)
    old,peak=objective(cost,start)
    if n<4:return start,old,peak,old,peak
    path=np.empty(n,int);path[0]=0;path[-1]=n-1
    remaining=np.ones(n,bool);remaining[[0,-1]]=False
    for i in range(1,n-1):
        path[i]=np.argmin(np.where(remaining,cost[path[i-1]],np.inf))
        remaining[path[i]]=False
    # One bounded pass of edge exchanges per seed, O(n^2). Never reselect.
    def improve(idx):
        for i in range(1,n-2):
            a,b=idx[i-1:i+1]
            c,d=idx[i+1:-1],idx[i+2:]
            gain=cost[a,b]+cost[c,d]-cost[a,c]-cost[b,d]
            gain[np.maximum(cost[a,c],cost[b,d])>peak]=-np.inf
            k=np.argmax(gain)
            if gain[k]>1.e-8:
                j=i+k+2
                idx[i:j]=idx[i:j][::-1]
        return idx
    options=[start,improve(start.copy()),improve(path)]
    best=min((r for r in options if objective(cost,r)[1]<=peak),key=lambda x:objective(cost,x))
    new,high=objective(cost,best)
    return best,old,peak,new,high

def run(base,dest):
    rows=[];dest.mkdir(parents=True,exist_ok=True)
    for robot in ('ur5e','franka','yuejiang'):
        data=json.loads((base/'data'/(robot+'.json')).read_text())
        sel=json.loads((base/'preflight'/robot/'selection.json').read_text())
        for phase in ('objects','background'):
            lookup={(a['stop'],a['arm']):a for a in data[phase] if a['role']=='train'}
            for arm in sorted({a['arm'] for a in sel[phase]}):
                chosen=[lookup[a['stop'],arm] for a in sel[phase] if a['arm']==arm]
                q=[a['q'] for a in chosen]; at=time.perf_counter()
                path,old,peak,new,high=order(q)
                elapsed=time.perf_counter()-at
                if sorted(path)!=list(range(len(q))) or path[0]!=0 or path[-1]!=len(q)-1 or high>peak or new>old:
                    raise ValueError('invalid proposed order')
                rows.append(dict(robot=robot,phase=phase,arm=arm,n=len(q),before_rad=old,after_rad=new,
                    before_max_rad=peak,after_max_rad=high,reduction_pct=100*(1-new/old) if old else 0,
                    compute_s=elapsed,hardware_executable=False,stop_order=' '.join(str(chosen[i]['stop']) for i in path)))
    with (dest/'route.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('out',type=Path)
    run(Path(__file__).resolve().parents[1],p.parse_args().out)
