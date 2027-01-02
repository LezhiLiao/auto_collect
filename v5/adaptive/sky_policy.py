"""One deterministic hemispherical set cover. No device, robot geometry or v3 inputs."""
import numpy as np,json
from pathlib import Path
SETTINGS=Path(__file__).with_suffix('.json')
def settings():
    pointer=json.loads(SETTINGS.with_name('settings.json').read_text())['lighting']
    cfg=json.loads((SETTINGS.parent.parent/pointer['policy']).read_text())
    if pointer['use_for_reconstruction'] or cfg['use_for_reconstruction'] or cfg['phase']!='lighting' or cfg['exposure_prior_us'] not in cfg['exposures_us']:
        raise ValueError('invalid lighting configuration')
    return cfg
def hemisphere(n):
    z=(np.arange(n)+.5)/n; a=np.arange(n)*2.399963229728653
    r=np.sqrt(1-z*z)
    return np.c_[r*np.cos(a),r*np.sin(a),z]
def world_points(origin,height,up,n):
    z=np.array(up,float);z/=np.linalg.norm(z)
    x=np.eye(3)[np.argmin(abs(z))]
    x-=z*(x@z); x/=np.linalg.norm(x)
    basis=np.stack([x,np.cross(z,x),z])
    rays=hemisphere(n)
    if height<=0:raise ValueError('positive overhead height required')
    return np.array(origin)+height*(rays@basis)/rays[:,2:],rays[:,2]
def footprint(T,xyz,camera,margin=0):
    p=(xyz-T[:3,3])@T[:3,:3]
    visible=(p[:,2]>0)&(np.abs(p[:,0])<1.3*p[:,2])&(np.abs(p[:,1])<1.3*p[:,2])
    if camera['lens']=='inverse_brown_conrady':visible &= (np.abs(p[:,0])<1.12*p[:,2])&(np.abs(p[:,1])<.64*p[:,2])
    j=np.flatnonzero(visible)
    x,y=(p[j,:2]/p[j,2:]).T
    clear=np.ones(len(x),bool)
    if 'body_mask' in camera:
        blocked=np.asarray(camera['body_mask'])
        if blocked.shape!=(272,272):raise ValueError('expected 272 x 272 normalized mask')
        clear=blocked[np.rint((y+1.36)*100).astype(int),np.rint((x+1.36)*100).astype(int)]==0
    lens=camera['lens']
    if lens in ['inverse_brown_conrady','brown_conrady']:
        k1,k2,p1,p2,k3=camera['dist']
        r=x*x+y*y
        d=1+r*(k1+r*(k2+k3*r))
        a,b=(x*d,y*d) if lens.startswith('inverse') else (x,y)
        x,y=x*d+2*p1*a*b+p2*(r+2*a*a),y*d+2*p2*a*b+p1*(r+2*b*b)
    elif lens not in ('none','pinhole'):raise ValueError('provide calibrated projection for this lens')
    x=x*camera['fx']+camera['cx'];y=y*camera['fy']+camera['cy']
    ok=(x>=margin)&(x<camera['width']-margin)&(y>=margin)&(y<camera['height']-margin)
    for a,b,c,d in camera.get('mask_rectangles_px',[]):
        ok &= ~((x>=a-margin)&(x<c+margin)&(y>=b-margin)&(y<d+margin))
    visible[j]=ok&clear
    return visible
def normray(x):return x/np.linalg.norm(x,axis=-1,keepdims=True)
def separated(T,Ts,xyz,conf):
    d=normray(xyz-T[:3,3])
    p=Ts[:,:3,3]
    return ((np.linalg.norm(p-T[:3,3],axis=1)>=conf['min_separation_m'])&
         (np.sum(d*normray(xyz-p),axis=1)<=np.cos(np.deg2rad(conf['min_parallax_deg']))))
def select(transforms,cameras,origin,height,up=(0,0,1),admissible=None,cost=None,conf=None):
    """transforms are CV camera-to-world poses from any adapter. Output is indices, never motion."""
    cfg=conf or settings()['selection']
    T=np.asarray(transforms,float)
    if T.ndim!=3 or T.shape[1:]!=(4,4) or len(T)==0 or not np.isfinite(T).all():raise ValueError('pose bank')
    if not np.allclose(T[:,:3,:3].transpose(0,2,1)@T[:,:3,:3],np.eye(3),atol=1e-5) or not np.allclose(np.linalg.det(T[:,:3,:3]),1):raise ValueError('invalid frame')
    pts,el=world_points(origin,height,up,cfg['directions'])
    if isinstance(cameras,dict):cameras=[cameras]*len(T)
    if len(cameras)!=len(T):raise ValueError('camera count')
    A=np.array([footprint(t,pts,c,cfg['pixel_margin']) for t,c in zip(T,cameras)])
    available=np.ones(len(T),bool)
    weight=(1+cfg['elevation_weight']*el**2).astype('f')
    first=np.full(len(pts),-1);parallax=np.zeros(len(pts),bool)
    gain=A.astype('f')
    result=[];checks=0;trace=[]
    while len(result)<cfg['max_views'] and available.any() and checks<cfg['max_candidate_checks']:
        fresh=first<0
        if (1-fresh.mean()>=cfg['desired_coverage'] and parallax.mean()>=cfg['min_redundant_coverage']):break
        # Prioritize every still reachable gap before additional parallax.
        scores=gain@weight
        if fresh.any():
            gap=gain@(fresh*weight)
            if np.any(gap[available]>0):
                scores=gap+.01*scores
                scores[gap<=0]=0
        if cost is not None:scores/=np.maximum(1.,np.asarray(cost(result)))
        scores[~available]=-1
        ranked=np.argsort(-scores,kind='stable')
        for i in ranked:
            if scores[i]<=0 or checks>=cfg['max_candidate_checks']:return finish(result,trace,checks,A)
            available[i]=False;checks+=1
            if admissible is None or admissible(i):break
        else:break
        old=~fresh&A[i]&~parallax
        parallax[old]|=separated(T[i],T[first[old]],pts[old],cfg)
        gain[:,parallax]=0
        new=fresh&A[i];first[new]=i
        if np.any(new):
            j=np.where(new)[0]
            for k in np.where(available)[0]:
                idx=j[A[k,j]]
                if len(idx):
                    gain[k,idx]=cfg['redundancy_weight']*separated(T[k],np.broadcast_to(T[i],(len(idx),4,4)),pts[idx],cfg)
        result.append(int(i))
        trace.append([float(np.mean(first>=0)),float(parallax.mean())])
    return finish(result,trace,checks,A)
def finish(ids,trace,checks,A):
    return dict(indices=ids,trace=trace,checked=checks,bank_union=float(A.any(0).mean()),selected_union=float(A[ids].any(0).mean()))

def complete(result,transforms,cameras,origin,height,up=(0,0,1),admissible=None,cost=None,conf=None):
    """Fixed second resolution in the same offline pass, no sensor feedback or retry."""
    cfg=conf or settings()['selection']
    T=np.array(transforms)
    if isinstance(cameras,dict):cameras=[cameras]*len(T)
    pts,_=world_points(origin,height,up,cfg['fine_directions'])
    ids=result['indices'].copy();margin=cfg['pixel_margin']
    counts=np.zeros(len(pts),int)
    for i in ids:counts+=footprint(T[i],pts,cameras[i],margin)
    fresh=pts[counts==0]
    if len(fresh):
        a=np.array([footprint(t,fresh,c,margin) for t,c in zip(T,cameras)])
        for _ in range(cfg['reserve_views']):
            gain=a.sum(1).astype(float)
            if cost is not None:gain/=cost(ids)
            for j in np.argsort(-gain,kind='stable'):
                if gain[j]<=0 or result['checked']>=cfg['max_candidate_checks']:break
                result['checked']+=1
                if admissible is None or admissible(j):
                    ids.append(int(j));a[:,a[j].copy()]=False
                    counts+=footprint(T[j],pts,cameras[j],margin)
                    break
                a[j]=False
            if counts.min()>=1:break
    return dict(result,coarse_indices=result['indices'],indices=ids,fine_counts=[float(np.mean(counts>=k)) for k in [1,2,3]])

def decide(transforms,cameras,origin,height,up=(0,0,1),admissible=None,cost=None,conf=None):
    """Single bounded decision. No resampling of a failed bank and no physical actions."""
    args=(transforms,cameras,origin,height,up,admissible,cost,conf)
    result=select(*args)
    decision=complete(result,*args)
    decision['status']='grid_covered' if decision['fine_counts'][0]==1 else 'incomplete'
    if not decision['indices']:decision['status']='no_usable_views'
    return decision

def manifest(data):
    """Adapters provide feasible items with unique IDs, intrinsics and world camera poses."""
    bank=data['candidates']
    keys=[r['id'] for r in bank]
    if len(set(keys))!=len(keys):raise ValueError('duplicate id')
    if any(item.get('feasible') is not True for item in bank):raise ValueError('expected a filtered camera bank')
    stat=decide([r['T_world_camera'] for r in bank],[data['cameras'][r['camera']] for r in bank],
                data['workspace_center_m'],data['plane_height_above_center_m'],data.get('up',[0,0,1]))
    return dict(stat,selected_ids=[keys[j] for j in stat['indices']],role='illumination_only',
                motion_authorized=False,policy=settings())

if __name__=='__main__':
    import argparse
    ap=argparse.ArgumentParser()
    ap.add_argument('input',type=Path);ap.add_argument('output',type=Path)
    args=ap.parse_args()
    with args.output.open('x') as f:json.dump(manifest(json.loads(args.input.read_bytes())),f,allow_nan=False,indent=2)
