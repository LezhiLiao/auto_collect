"""Direct RGB strip estimation. No access to any prior lamp coordinates."""
from pathlib import Path
import numpy as np, cv2
from adaptive.search import read,write
from adaptive.sky_fit import rays,project,fit_tilt,verify_tilt
cv2.setNumThreads(2)

def segment(p,level=.5,us=None):
    d=read(p)
    if d.get('phase')!='lighting' or d.get('role')!='illumination_only' or d['use_for_reconstruction']:raise ValueError('lighting data only')
    w=d['wrist'] if us is None else next(e['wrist'] for e in d['exposures'] if e['exposure_us']==us)
    im=cv2.imread(str(p.parent/w['color']))
    gray=im.max(2)
    t=max(38,np.percentile(gray,99.97)*level)
    n,lab,stat,_=cv2.connectedComponentsWithStats(np.uint8(gray>=t))
    K=np.asarray(w['T_base_camera'])
    o=K[:3,3]
    def measure(xy):
        raw=rays(xy,w)
        local=raw@K[:3,:3]
        points=local[:,:2];center=points.mean(0)
        ev,V=np.linalg.eigh(np.cov(points.T))
        side=V[:,0];u=V[:,1]
        plane=K[:3,:3]@np.r_[side,-side@center]
        plane/=np.linalg.norm(plane)
        spread=(points-center)@u
        samples=np.percentile(spread,[3,97])
        ends=np.c_[center+samples[:,None]*u,np.ones(2)]@K[:3,:3].T
        return dict(normal=plane,r=raw,ends=ends,xy=xy,length=np.ptp(samples)*w['fx'],
                    aspect=np.sqrt(ev[1]/max(1e-10,ev[0])))
    groups=[];unknown=[]
    for i in np.argsort(-stat[1:,4])+1:
        if stat[i,4]<60:continue
        xy=np.argwhere(lab==i)[:,::-1]
        row=measure(xy)
        if row['length']<40 or row['aspect']<3 or row['ends'][:,2].mean()<=.05:
            unknown.append(stat[i].tolist());continue
        for k,s in enumerate(groups):
            if max(abs(row['ends']@s['normal']))*w['fx']<3.5:
                groups[k]=measure(np.vstack([s['xy'],xy]))
                break
        else:groups.append(row)
    for k,r in enumerate(groups):
        mask=np.zeros(gray.shape,np.uint8)
        mask[r['xy'][:,1],r['xy'][:,0]]=1
        pix=im[cv2.erode(mask,np.ones((5,5),np.uint8))>0][:,::-1]
        r.update(o=o,n=r['normal'][:2],b=-r['normal'][2],id=d['id'],part=k,w=w,threshold=t,
                 rgb=np.median(pix,0).tolist() if len(pix) else None,clipped=float((pix.max(1)>=253).mean()) if len(pix) else None)
    return groups,unknown

def match(rows):
    from itertools import combinations
    candidates={}
    if len(rows)<3:return []
    N=np.array([x['normal'] for x in rows]);O=np.array([x['o'] for x in rows])
    E=np.array([x['ends'] for x in rows]);ids=np.array([x['id'] for x in rows])
    for j,k in combinations(range(len(rows)),2):
        if ids[j]==ids[k] or np.linalg.norm(O[j]-O[k])<.07:continue
        U=np.cross(N[j],N[k])
        if np.linalg.norm(U)<np.sin(np.radians(1.5)):continue
        U/=np.linalg.norm(U)
        if abs(U[2])>.30:continue
        P=np.linalg.solve([N[j],N[k],U],[O[j]@N[j],O[k]@N[k],0])
        if not 1.1<P[2]<5:continue
        normals=np.cross(P-O,U)
        normals/=np.linalg.norm(normals,axis=1)[:,None]
        err=np.max(abs((E*normals[:,None,:]).sum(2)),axis=1)*np.array([r['w']['fx'] for r in rows])
        used={}
        for i in np.argsort(err):
            if err[i]>5:break
            used.setdefault(ids[i],int(i))
        g=tuple(sorted(used.values()))
        if len(g)>=3 and j in g and k in g:
            candidates[g]=float(np.median(err[list(g)]))
    result=[];used=set()
    for g,e in sorted(candidates.items(),key=lambda t:(-len(t[0]),t[1])):
        group=[i for i in g if i not in used]
        if len(group)<3:continue
        try:f=fit_tilt([rows[i] for i in group])
        except ValueError:continue
        if not .008<f['width_m']<.50 or not 1.1<f['center_m'][2]<5.:continue
        used.update(group);result.append(group)
    return result

def scan(root,level=.5,us=None):
    rows=[];unmatched=[]
    for p in sorted(root.glob('lighting/*/sample.json')):
        group,other=segment(p,level,us)
        rows.extend(group);unmatched.append(other)
    return rows,match(rows),unmatched

def refine(group):
    from scipy.optimize import least_squares
    initial=fit_tilt(group)
    axis=np.array(initial['axis']);point=np.array(initial['center_m'])
    yaw=np.arctan2(axis[1],axis[0]); tilt=np.arcsin(axis[2])
    def line(p):
        x,z,angle,theta=p
        side=np.array([-np.sin(angle),np.cos(angle),0])
        u=np.array([np.cos(angle)*np.cos(theta),np.sin(angle)*np.cos(theta),np.sin(theta)])
        return np.array([0,0,z])+side*x,u,side
    p0=[point@initial['side'],point[2]-point@axis*np.sin(tilt),yaw,tilt]
    # Pixel-scale objective balances long and short clipped fragments.
    centers=[]
    for g in group:
        r=g['r'];xy=g['xy']
        a=np.linalg.eigh(np.cov(xy.T))[1][:,1]
        intervals=np.floor((xy-xy.mean(0))@a/12)
        # Median over transverse slices avoids most edge and split bias.
        ids=np.argsort(intervals)
        runs=np.split(ids,np.flatnonzero(np.diff(intervals[ids]))+1)
        centers.append(np.stack([np.mean(r[u],axis=0) for u in runs if len(u)>=18]))
    def residual(p):
        center,u,side=line(p);err=[]
        for g,c in zip(group,centers):
            n=np.cross(center-g['o'],u)
            err.append((c@n)*g['w']['fx']/np.linalg.norm(n))
        return np.concatenate(err)
    solution=least_squares(residual,p0,loss='soft_l1',f_scale=1.0,max_nfev=80)
    p,u,side=line(solution.x)
    normal=np.cross(u,side)
    bounds=[]
    for g in group:
        t=(p-g['o'])@normal/(g['r']@normal)
        if t.min()<=0:raise ValueError('invalid depths')
        pts=g['o']+t[:,None]*g['r']-p
        bounds.append([*np.percentile(pts@u,[.2,99.8]),*np.percentile(pts@side,[.5,99.5])])
    bounds=np.asarray(bounds)
    lo=bounds[:,0].min();hi=bounds[:,1].max()
    widths=bounds[:,3]-bounds[:,2]
    width=np.median(widths)
    center=p+u*(lo+hi)/2
    rgb=[g['rgb'] for g in group if g['rgb']]
    return dict(center_m=center.tolist(),endpoints_m=[(p+u*lo).tolist(),(p+u*hi).tolist()],axis=u.tolist(),
           side=side.tolist(),plane_normal=normal.tolist(),length_m=hi-lo,width_m=width,
           tilt_deg=np.degrees(np.arcsin(u[2])),yaw_deg=np.degrees(np.arctan2(u[1],u[0]))%180,
           residual_px=np.median(abs(residual(solution.x))),support_bounds=bounds.tolist(),
           support_stops=[g['id'] for g in group],rgb=np.median(rgb,axis=0).tolist() if rgb else None)

def axis_check(v,f):
    # Midpoints of 12px slices also work on distant strips only a few pixels wide.
    xy=v['xy'];r=v['r'];a=np.linalg.eigh(np.cov(xy.T))[1][:,1]
    intervals=np.floor((xy-xy.mean(0))@a/12)
    ids=np.argsort(intervals)
    runs=np.split(ids,np.flatnonzero(np.diff(intervals[ids]))+1)
    rays0=np.stack([np.mean(r[u],axis=0) for u in runs if len(u)>=18])
    c=np.array(f['center_m']);direction=np.array(f['axis']);normal=np.array(f['plane_normal'])
    depth=((c-v['o'])@normal)/(rays0@normal)
    if depth.min()<=0:raise ValueError('invalid validation depth')
    pts=v['o']+rays0*depth[:,None]
    u=(pts-c)@direction
    actual=project(pts,v['w']);expected=project(c+u[:,None]*direction,v['w'])
    err=np.linalg.norm(actual-expected,axis=1)
    if not len(err) or not np.all(np.isfinite(err)):raise ValueError('empty or invalid residual')
    return dict(median_axis_px=float(np.median(err)),p90_axis_px=float(np.percentile(err,90)),
        outside_axial_span_fraction=float(np.mean(abs(u)>f['length_m']/2)),n_slices=len(err))

def summarize(root,us=None,level=.5):
    rows,groups,other=scan(root,level,us)
    fits=[]
    for group in groups:
        chosen=[rows[j] for j in group]
        try:f=refine(chosen)
        except (ValueError,np.linalg.LinAlgError):continue
        f['components']=[[g['id'],g['part']] for g in chosen]
        errors=[]
        for i,v in enumerate(chosen):
            try:
                aux=refine(chosen[:i]+chosen[i+1:])
                e=axis_check(v,aux)
                errors.append(dict(stop=v['id'],center_m=aux['center_m'],length_m=aux['length_m'],width_m=aux['width_m'],**e))
            except (ValueError,np.linalg.LinAlgError):pass
        f['loo']=errors
        fits.append(f)
    selected=[dict(stop=x['id'],part=x['part'],pixels=len(x['xy']),length_px=x['length'],rgb=x['rgb'],clipped=x['clipped']) for x in rows]
    return dict(lamps=sorted(fits,key=lambda v:v['center_m'][0]),observed=selected,other=other)
