"""Diagnostic for a single straight LED strip in an isolated wrist exposure sweep."""
import numpy as np, cv2, json
from pathlib import Path
from reconstruction.register_fixed import undistort
from adaptive.search import read,write
from scipy.optimize import least_squares
cv2.setNumThreads(2)

def rays(uv,w):
    xy=undistort((uv-[w['cx'],w['cy']])/[w['fx'],w['fy']],w['lens'],np.array(w['dist']))
    return np.c_[xy,np.ones(len(xy))]@np.array(w['T_base_camera'])[:3,:3].T

def project(xyz,w):
    t=np.array(w['T_base_camera'])
    p=(xyz-t[:3,3])@t[:3,:3]
    xy=p[:,:2]/np.maximum(p[:,2:],1e-6)
    x,y=xy.T
    k1,k2,p1,p2,k3=w['dist']
    if w['lens'] not in ('inverse_brown_conrady','brown_conrady','pinhole','none'):
        raise ValueError('unsupported lens')
    if w['lens'] in ('pinhole','none') and np.any(w['dist']):
        raise ValueError('pinhole has distortion')
    with np.errstate(over='ignore',invalid='ignore'):
        r=x*x+y*y
        fac=1+r*(k1+r*(k2+r*k3))
        u,v=(x*fac,y*fac) if w['lens']=='inverse_brown_conrady' else (x,y)
        uv=np.c_[x*fac+2*p1*u*v+p2*(r+2*u*u),y*fac+2*p2*u*v+p1*(r+2*v*v)]
        uv=uv*[w['fx'],w['fy']]+[w['cx'],w['cy']]
    uv[(p[:,2]<=0)|~np.isfinite(uv).all(1)|(abs(x)>1.15)|(abs(y)>.68)]=-100
    return uv

def line(f,along,normal=0.):
    axis=np.pad(np.asarray(f['axis']),(0,3-len(f['axis'])))
    side=np.pad(np.asarray(f['side']),(0,3-len(f['side'])))
    return np.array(f['center_m'])+np.asarray(along)[...,None]*axis+np.asarray(normal)[...,None]*side

def validate(v,f):
    # Actual mask centre across occupied transverse slices, no predictions used to filter points.
    xyz=v['o']+(f['center_m'][2]-v['o'][2])*v['r']
    x=(xyz-np.array(f['center_m']))[:,:2]@f['axis']
    d=(xyz-np.array(f['center_m']))[:,:2]@f['side']
    per=[];widths=[]
    for cell in np.unique(np.floor(x/.025)):
        use=(np.floor(x/.025)==cell)
        if use.sum()<40:continue
        a,b=np.percentile(d[use],[2,98])
        p=project(line(f,np.full(4,np.median(x[use])),[(a+b)/2,0,a,b]),v['w'])
        per.append(np.linalg.norm(p[0]-p[1]))
        widths.append(np.linalg.norm(p[2]-p[3]))
    return dict(center_error_median_px=float(np.median(per)),center_error_p90_px=float(np.percentile(per,90)),
        strip_width_px=float(np.median(widths)),observed_outside_length=float(np.mean(abs(x)>f['length_m']/2)),
        estimated_height_m=f['center_m'][2],estimated_length_m=f['length_m'],estimated_width_m=f['width_m'])

def color(path,v):
    core=cv2.erode(v['mask'].astype('uint8'),np.ones((7,7),np.uint8))>0
    out=[]
    for row in read(path)['exposures']:
        w=row['wrist']
        rgb=cv2.imread(str(path.parent/w['color']))[core,::-1]
        ok=(np.max(rgb,1)<253)
        out.append(dict(us=row['exposure_us'],clip=float(1-ok.mean()),core_n=len(rgb),
               rgb=np.median(rgb,axis=0).tolist(),p10=np.percentile(rgb,10,axis=0).tolist(),
               p90=np.percentile(rgb,90,axis=0).tolist()))
    return out

def fit_tilt(vs):
    # A 2D line in normalized coordinates defines a plane through the measured optical centre.
    planes=np.array([[*v['n'],-v['b']] for v in vs])
    origins=np.array([v['o'] for v in vs])
    n=planes/np.linalg.norm(planes,axis=1,keepdims=True)
    u,s,vh=np.linalg.svd(n,full_matrices=False)
    if len(vs)<3 or s[1]<.025: raise ValueError('weak baseline')
    axis=vh[-1]
    if axis[1]>0:axis=-axis
    side=np.cross([0.,0.,1.],axis)
    side/=np.linalg.norm(side)
    normal=np.cross(axis,side)
    point=np.linalg.lstsq(np.vstack([n,axis]),np.r_[(origins*n).sum(1),0.],rcond=None)[0]
    spans=[]
    for v in vs:
        dist=((point-v['o'])@normal)/(v['r']@normal)
        if dist.min()<.1:raise ValueError('invalid plane')
        xyz=v['o']+v['r']*dist[:,None]-point
        spans.append([*np.percentile(xyz@axis,[.2,99.8]),*np.percentile(xyz@side,[.5,99.5])])
    edges=np.array(spans)
    a,b=edges[:,0].min(),edges[:,1].max()
    center=point+axis*(a+b)/2
    return dict(center_m=center.tolist(),axis=axis.tolist(),side=side.tolist(),plane_normal=normal.tolist(),
           endpoints_m=[(point+a*axis).tolist(),(point+b*axis).tolist()],width_m=float(np.median(edges[:,3]-edges[:,2])),
           length_m=float(b-a),tilt_deg=float(np.degrees(np.arcsin(axis[2]))),ranges=edges.tolist(),
           width_assumption='no roll around strip axis, visible light-emitting portion only')

def verify_tilt(v,f):
    center=np.array(f['center_m']);axis=np.array(f['axis']);side=np.array(f['side'])
    normal=np.array(f['plane_normal'])
    depth=((center-v['o'])@normal)/(v['r']@normal)
    xyz=v['o']+v['r']*depth[:,None]-center
    x=xyz@axis;d=xyz@side
    idx=np.floor(x/.025)
    errors=[]
    for j in np.unique(idx):
        a=idx==j
        if a.sum()<40:continue
        lo,hi=np.percentile(d[a],[2,98])
        p=center+np.median(x[a])*axis
        pp=project(np.stack([p,p+side*(lo+hi)/2]),v['w'])
        errors.append(np.linalg.norm(pp[0]-pp[1]))
    return dict(median_axis_px=float(np.median(errors)),p90_axis_px=float(np.percentile(errors,90)),
                outside_axial_span_fraction=float(np.mean(abs(x)>f['length_m']/2)),n_slices=len(errors))
