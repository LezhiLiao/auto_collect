"""Post-hoc labels on unchanged, training-only difference evidence. No effect on scoring."""
import json
from pathlib import Path
import argparse
import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from reconstruction.geometry import cloud,training
from reconstruction.build_scene import load,read
from reconstruction.register_fixed import transform,save,sha


def small_board(scene, rows, dims):
    """Use only newly acquired training wrist images and metric depth for board annotation."""
    if not dims: return None
    w,h=dims
    for r in rows:
        if r['cam']!='wrist':
            continue
        name=r['name']
        im=load(scene/'dataset/train_images'/(name+'.png'))
        ok,corners=cv2.findChessboardCorners(cv2.cvtColor(im[:,:,:3], cv2.COLOR_BGR2GRAY), (w,h),
                      flags=cv2.CALIB_CB_FAST_CHECK|cv2.CALIB_CB_ADAPTIVE_THRESH|cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok:
            continue
        uv=corners.reshape(-1,2)
        with np.load(scene/'dataset/depth'/(name+'.npz')) as f:
            z=f['depth']
        Z=np.array([np.median(z[max(0,y-2):y+3,max(0,x-2):x+3]) for x,y in np.rint(uv).astype(int)])
        valid=Z>0
        if valid.sum()<max(6,w*h*.54):
            continue
        k=np.asarray(r['K'])
        xyz=transform(np.asarray(r['T_base_camera']),np.c_[(uv-k[2:])/k[:2],np.ones(len(uv))]*Z[:,None])
        xy=np.c_[np.indices((h,w))[1].ravel(),np.indices((h,w))[0].ravel(),np.ones(len(uv))]
        m=np.linalg.lstsq(xy[valid],xyz[valid],rcond=None)[0]
        err=np.median(np.linalg.norm((xy@m-xyz)[valid],axis=1))
        if err<.006:
            quad=np.c_[[[-1,-1],[w,-1],[w,h],[-1,h]],np.ones(4)]@m
            return dict(train_frame=name,median_fit_m=float(err),corners_estimate=quad.tolist())
    return None


def observed_views(scene, rows, points, center):
    counts=np.zeros(len(points),dtype=int)
    angles=[]
    for r in rows:
        if r['cam']!='wrist':
            continue
        c=np.asarray(r['T_base_camera'])
        q=(points-c[:3,3])@c[:3,:3]
        pos=np.flatnonzero(q[:,2]>.1)
        k=np.array(r['K'])
        xy=np.rint(q[pos,:2]/q[pos,2:3]*k[:2]+k[2:]).astype(int)
        with np.load(scene/'dataset/depth'/(r['name']+'.npz')) as f:
            z=f['depth']
        ok=((xy>=0)&(xy<z.shape[::-1])).all(1)
        x,y=xy[ok].T
        seen=pos[ok][abs(z[y,x]-q[pos[ok],2]) < .009]
        counts[seen]+=1
        if len(seen)>=30:
            d=c[:3,3]-center
            angles.append(int((np.arctan2(d[1],d[0])%(2*np.pi))*8/(2*np.pi)))
    return dict(wrist_views_ge30_points=len(angles),azimuth_bins_of_8=len(set(angles)),
                median_views_per_point=float(np.median(counts)),fraction_seen_ge3_views=float((counts>=3).mean()))


def audit(scene,folder,region_file):
    rows=training(scene)
    meta=read(region_file)
    with np.load(folder/'evidence.npz') as f:
        pts=f['xyz'][f['changed']]
        rgb=f['rgb'][f['changed']]
    out=folder/'annotation'
    out.mkdir(exist_ok=False)
    info=dict(scope='Only the fresh training geometry. Coarse name hints are not ground truth. All scores unchanged.',
              source_sha=sha(region_file),total=len(pts),names={},
              relighting='No independently measured illumination or BRDF. These are candidate surface samples with baked colors.')
    # Separate tags do not alter the original difference cloud, labels or metrics.
    has_board=meta.get('board',{}).get('T_base_board') is not None
    large=np.zeros(len(pts),bool)
    if has_board:
        q=transform(np.linalg.inv(meta['board']['T_base_board']),pts)
        large=((q[:,:2]>=-.01)&(q[:,:2]<=np.asarray(meta['board']['size_m'])+.01)).all(1)&(abs(q[:,2])<=.035)
    board=small_board(scene,rows,meta.get('checker_inner_wh'))
    small=np.zeros(len(pts),bool)
    if board:
        corners=np.array(board['corners_estimate'])
        x,y,z=np.linalg.lstsq(np.column_stack((corners[1]-corners[0],corners[3]-corners[0],
            np.cross(corners[1]-corners[0],corners[3]-corners[0]))),(pts-corners[0]).T,rcond=None)[0]
        small=(x>=-.05)&(x<=1.05)&(y>=-.05)&(y<=1.05)&(abs(z)*np.linalg.norm(np.cross(corners[1]-corners[0],corners[3]-corners[0]))<.025)
    info.update(large_board_pose_available=has_board,large_board_overlap=int(large.sum()) if has_board else None,small_checkerboard_removed_reported=None,
                small_board_fit=board,small_board_overlap=int(small.sum()) if board else None)
    for label,mask in [('large_board',large),('small_board',small)]:
        if mask.any():
            cloud(out/(label+'.ply'),pts[mask],rgb[mask])
    keys=list(meta['objects'])
    scores=[]
    for key in keys:
        region=meta['objects'][key]
        lo,hi=np.asarray(region['coarse_keepout_m'])
        center=np.asarray(region['estimated_center_m'])
        scores.append(np.where(((pts>=lo)&(pts<=hi)).all(1),np.linalg.norm((pts-center)/(hi-lo),axis=1),np.inf))
    cost=np.stack(scores,1)
    labels=cost.argmin(1)
    labels[~np.isfinite(cost.min(1))]=-1
    info['overlapping_boxes']=int((np.isfinite(cost).sum(1)>1).sum())
    info['unmatched_points']=int((labels<0).sum())
    if (labels<0).any():
        cloud(out/'unmatched.ply',pts[labels<0],rgb[labels<0])
    edges=cKDTree(pts).query_pairs(.009,output_type='ndarray')
    graph=coo_matrix((np.ones(len(edges),'uint8'),(edges[:,0],edges[:,1])),shape=(len(pts),len(pts)))
    num,groups=connected_components(graph,directed=False)
    info['components_total']=int(num)
    info['unmatched_components_ge30']=int((np.bincount(groups[labels<0],minlength=num)>=30).sum())
    hits=np.array([np.bincount(groups[labels==i],minlength=num) for i in range(len(keys))])
    info['components_with_multiple_labels']=[dict(component=int(j),labels=[keys[i] for i in np.flatnonzero(hits[:,j]>=30)])
                for j in np.flatnonzero((hits>=30).sum(0)>1)]
    np.savez_compressed(out/'labels.npz',label=labels,component=groups,large_board=large,small_board=small)
    for i,key in enumerate(keys):
        mask=labels==i
        ids=np.flatnonzero(hits[i]>=30)
        rec=info['names'][key]=dict(points=int(mask.sum()),component_ids=ids.tolist(),
                    unmatched=not bool(len(ids)),split_candidate=len(ids)>1,
                    merged_candidate=bool(((hits[:,ids]>=30).sum(0)>1).any()),
                    large_board_overlap=int((large&mask).sum()) if has_board else None,small_board_overlap=int((small&mask).sum()) if board else None)
        if mask.any():
            rec.update(observed_views(scene,rows,pts[mask],np.median(pts[mask],axis=0)))
    save(out/'result.json',info)
    print('annotated',len(pts),'changes')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('objects',type=Path)
    p.add_argument('changes',type=Path)
    p.add_argument('regions',type=Path)
    a=p.parse_args()
    cv2.setNumThreads(2)
    audit(a.objects,a.changes,a.regions)
