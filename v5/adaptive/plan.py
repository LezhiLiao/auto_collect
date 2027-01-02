"""Deterministic view selection on a filtered camera bank. Never sends commands."""
import numpy as np
from scipy.spatial.distance import cdist
from reconstruction.register_fixed import rigid
import math

class Bank:
    def __init__(self, data):
        self.opt=data['budget']
        self.start=np.array(data['start'],float)
        self.targets={k:np.asarray(v,float) for k,v in data['targets'].items()}
        self.roi=np.asarray(data['roi'],float)
        self.rect=data['usable_xyxy']
        self.depth=data['range_m']
        self.z=data['table_z_m']
        items=data['candidates']
        if not items or any(r.get('feasible') is not True for r in items):
            raise ValueError('provide feasible candidate rows')
        self.q=np.asarray([r['q'] for r in items],float)
        self.t=np.stack([rigid(r['T_base_camera']) for r in items])
        if (not np.isfinite(self.q).all() or self.q.shape!=(len(items),len(self.start))
                or len(np.unique(self.q,axis=0))!=len(items) or np.any(self.t[:,2,2]>=-1e-5)
                or np.any(self.t[:,2,3]<=self.z) or not np.all(self.roi[1]>self.roi[0])):
            raise ValueError('invalid or duplicate view')
        self.near=data.get('near',[])
        self.lookup={tuple(q):i for i,q in enumerate(self.q)}
    def cache(self):return self.q,self.t
    def camera(self,q):return self.t[self.lookup[tuple(q)]]
    def aim(self,t):
        c=t[...,:3,3];a=t[...,:3,2]
        return c[...,:2]+a[...,:2]*((self.z-c[...,2])/a[...,2])[...,None]
    def region(self,p):
        lo,hi=self.roi
        if p[0]<lo[0]:return 'left'
        if p[0]>hi[0]:return 'right'
        if p[1]<lo[1]:return 'outer'
        if p[1]>hi[1]:return 'inner'
        return 'operation'

def angles(v):
    return np.degrees(np.arctan2(v[...,1],v[...,0]))%360
def delta(a,b):return np.abs((a-b+180)%360-180)
def largest_gap(a):
    x=np.sort(np.array(a)%360)
    return float(np.max(np.diff(np.r_[x,x[0]+360]))) if len(x) else 360.
def order(start,views):
    # Nearest neighbour followed by bounded 2-opt. Closed joint-space tour.
    qq=np.array([start]+[v['q'] for v in views])
    d=cdist(qq,qq,metric='chebyshev')
    seq=[0];left=set(range(1,len(qq)))
    while left:
        nxt=min(left,key=lambda j:(d[seq[-1],j],j))
        left.remove(nxt);seq.append(nxt)
    seq.append(0)
    for _ in range(40):
        a,b=np.array(seq[:-1]),np.array(seq[1:])
        diff=d[a[:,None],a]+d[b[:,None],b]-d[a,b][:,None]-d[a,b]
        i,j=np.unravel_index(np.argmin(np.triu(diff,2)),diff.shape)
        if diff[i,j]>=-1e-8:break
        seq[i+1:j+1]=seq[j:i:-1]
    return [views[i-1] for i in seq[1:-1]]

class Planner:
    def __init__(self,w):
        self.w=w;self.q,self.t=w.cache();self.c=self.t[:,:3,3]
        self.aim=w.aim(self.t)
        self.zone=np.array([w.region(a) for a in self.aim])
        self.targets={}
        for k,center in w.targets.items():
            v=self.c-center
            proj=np.einsum('nji,nj->ni',self.t[:,:3,:3],-v)
            x,y=(proj[:,:2]/proj[:,2:]).T
            u,b,r,t=w.rect;near,far=w.depth
            valid=(x>u)&(x<r)&(y>b)&(y<t)&(proj[:,2]>near)&(proj[:,2]<far)
            self.targets[k]=dict(az=angles(v),valid=valid,r=np.linalg.norm(v,axis=1),
                    el=np.degrees(np.arctan2(v[:,2],np.linalg.norm(v[:,:2],axis=1))),
                    off=np.hypot(x-(u+r)/2,y-(b+t)/2))
        self.used=set()
    def point(self,q,kind,**kw):
        t=self.w.camera(q); a=self.w.aim(t)
        return dict(q=list(q),kind=kind,optical_xy_m=a.tolist(),c2w=t.tolist(),**kw)

    def background(self):
        n=self.w.opt['background']
        m=round(n*self.w.opt['operation_ratio'])
        lo,hi=self.w.roi
        cells=np.floor((self.aim-lo)/(hi-lo)*[5,3]).astype(int).clip([0,0],[4,2])
        views=[]
        def sample(mask,count,zone):
            ids=np.flatnonzero(mask)
            if len(ids)<count:raise ValueError('insufficient candidates in '+zone)
            for _ in range(count):
                if not views:
                    idx=ids[np.argmin(np.linalg.norm(self.q[ids]-self.w.start,axis=1))]
                else:
                    dist=cdist(self.aim[ids],[v['optical_xy_m'] for v in views]).min(1)
                    idx=ids[dist.argmax()]
                views.append(self.point(self.q[idx],zone,zone=zone))
                ids=ids[ids!=idx]
        for k,(i,j) in enumerate(np.ndindex(5,3)):
            sample((self.zone=='operation')&(cells[:,0]==i)&(cells[:,1]==j),m//15+int(k<m%15),'operation')
        for k,name in enumerate(['left','right','inner','outer']):
            sample(self.zone==name,(n-m)//4+int(k<(n-m)%4),name)
        return order(self.w.start,views)
    def objects(self):
        out=[]
        for k in self.targets:
            for a in [r for r in self.w.near if r['target']==k][:self.w.opt['near_per_object']]:
                out.append(self.point(self.q[a['index']],'near',target=k))
        # Seek complementary directions, rewarding poses that see several targets.
        n=self.w.opt['objects']
        if len(out)>n:raise ValueError('near budget')
        qdist=cdist(self.q,[self.w.start]+[v['q'] for v in out]).min(1)
        multiplicity=sum(d['valid'].astype(int) for d in self.targets.values())
        seen={k:[] for k in self.targets}
        # Allocate scarce directions before filling in the easy ones.
        for _ in range(4):
            for k,d in self.targets.items():
                valid=d['valid']&(d['el']<75)&(d['el']>18)
                candidates=valid&(qdist>.06)
                if not np.any(candidates) or len(out)>=n:continue
                old=np.array([d['az'][i] for i in np.where(valid&(qdist<=.00001))[0]])
                if len(old) and largest_gap(old)<170 and len(set(old//45))>=4:continue
                spacing=np.min(delta(d['az'][:,None],old),axis=1) if len(old) else np.full(len(self.q),140.)
                merit=spacing-13*qdist-8*d['off']
                i=int(np.argmax(np.where(candidates,merit,-1e6)))
                seen[k].append(i);qdist=np.minimum(qdist,np.linalg.norm(self.q-self.q[i],axis=1))
                out.append(self.point(self.q[i],'object',target=k))
        while len(out)<n:
            idxs=[]; merits=[]
            for k,d in self.targets.items():
                diversity=np.full(len(self.q),1.)
                if seen[k]:
                    j=np.array(seen[k])
                    diversity=np.min(np.hypot(delta(d['az'][:,None],d['az'][j])/60,
                                        (d['el'][:,None]-d['el'][j])/30),axis=1).clip(0.,1.4)
                merit=(diversity+.06)*(.8+.14*multiplicity)/(1+1.5*qdist+1.2*d['off'])
                ok=d['valid']&(qdist>.06)&(d['el']>18)
                gain=np.where(ok,merit/(1+len(seen[k])*.08),-1.)
                i=int(np.argmax(gain));idxs.append((k,i));merits.append(gain[i])
            if max(merits)<0:raise ValueError('insufficient object poses')
            k,i=idxs[np.argmax(merits)]
            seen[k].append(i); qdist=np.minimum(qdist,np.linalg.norm(self.q-self.q[i],axis=1))
            out.append(self.point(self.q[i],'object',target=k))
        return order(self.w.start,out)
    def supplement(self,report,feasible):
        views=[];missing=[]; req=report['requests']
        # A bounded local segment search before the independent full path audit.
        def corridor(a,b):
            return all(feasible(q) for q in np.linspace(a,b,1+math.ceil(max(abs(a-b))/.018))[1:])
        home=self.w.start
        for item in sorted(req,key=lambda x:x['priority']):
            k=item['target']; d=self.targets[k]; az=item['azimuth_deg']
            diff=delta(d['az'],az)
            ok=d['valid'] & (diff<=35) & (d['el']>18)
            if 'missing_closeup' in item['reason']:ok &= d['r']<=.4
            if 'azimuth_gap' in item['reason']:ok &= d['el']<=75
            if 'elevation_gap' in item['reason']:ok &= abs(d['el']-item['elevation_deg'])<=10
            if views:ok &= cdist(self.q,[x['q'] for x in views]).min(1)>.09
            cost=diff+abs(d['el']-item['elevation_deg'])*.45+abs(d['r']-item['distance_m'])*35+10*d['off']
            if not ok.any() or len(views)>=self.w.opt['max_extra']:
                missing.append(dict(item,blocked='budget' if ok.any() else 'no candidate within 35 degrees'))
                continue
            # Try only a bounded number of alternative endpoints. Home is the park between rays.
            j=next((int(i) for i in np.argsort(np.where(ok,cost,np.inf))[:12]
                    if ok[i] and corridor(home,self.q[i])),None)
            if j is None:
                missing.append(dict(item,blocked='no direct park corridor'))
                continue
            views.append(self.point(self.q[j],'supplement',target=k,requested=item,achieved_azimuth_deg=float(d['az'][j])))
        return order(self.w.start,views),missing
