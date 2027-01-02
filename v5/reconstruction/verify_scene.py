"""Render the frozen PLY on camera poses kept wholly outside PGSR and calibration."""
import argparse
import csv
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
from .build_scene import training_stops, PGSR, TEST, COUNTS, SIZE, record, valid, load, write, rectify, read
from .register_fixed import rigid, require, sha, save


def renderer(ply):
    sys.path.insert(0, str(PGSR))
    import torch
    from scene.cameras import Camera
    from scene.gaussian_model import GaussianModel
    from gaussian_renderer import render
    from utils.graphics_utils import focal2fov
    torch.set_num_threads(2)
    g = GaussianModel(3)
    g.load_ply(str(ply))
    pipe = SimpleNamespace(convert_SHs_python=False,compute_cov3D_python=False,debug=False)
    black = torch.zeros(3, device='cuda')

    @torch.no_grad()
    def frame(t,k):
        width,height = SIZE
        require(np.allclose(k[2:], [width/2,height/2]), 'off-centre projection')
        W = np.linalg.inv(t)
        cam = Camera(colmap_id=0, R=W[:3,:3].T, T=W[:3,3], FoVx=focal2fov(k[0],width),
                     FoVy=focal2fov(k[1],height), depth_params=None, image_width=width, image_height=height,
                     image_path='', depth_path='', image_name='frozen', uid=0, preload_img=False)
        pred = render(cam,g,pipe,black,app_model=None,return_plane=True,return_depth_normal=False)
        color = pred['render'].clamp(0,1).permute(1,2,0).contiguous().cpu().numpy()
        z = pred['plane_depth'].squeeze().cpu().numpy()
        alpha = pred['rendered_alpha'].squeeze().cpu().numpy()
        require(np.isfinite(color).all() and z.shape == color.shape[:2], 'bad render')
        return np.rint(color[:,:,::-1]*255).astype('uint8'), z, alpha
    return frame


def metric(gt, pred, depth, z, alpha, mask):
    require(mask.sum() >= 500, 'insufficient static pixels')
    residual = (pred.astype('f') - gt)/255.
    mse = float(np.square(residual[mask]).mean())
    known = mask & (depth>0)
    good = known & np.isfinite(z) & (z>.01) & (alpha>.5)
    err = np.abs(z[good]-depth[good])
    return dict(pixels=int(mask.sum()), mask_sha256=__import__('hashlib').sha256(mask.astype('uint8').tobytes()).hexdigest(),
                psnr_db=float(-10*np.log10(max(1.e-12,mse))),measured_z_pixels=int(known.sum()),
                depth_coverage=float(good.sum()/max(1,known.sum())), depth_pixels=int(good.sum()),
                z_median_mm=float(np.median(err)*1000) if len(err) else None,
                z_p90_mm=float(np.percentile(err,90)*1000) if len(err) else None)


def verify(base, out):
    meta=read(out/'prepared.json')
    phase=meta['phase']
    model=read(out/'model.json')
    ply=Path(model['ply'])
    require(ply==out/'model/point_cloud/iteration_18000/point_cloud.ply' and sha(ply)==model['sha256'],'model identity')
    stops=set(TEST[phase])
    reg=read(out/'registration/result.json')
    require(sha(out/'registration/result.json')==meta['registration_sha256'], 'registration changed')
    require(reg['passed']==meta['fixed_used'], 'fixed camera gate')
    ds=out/'dataset'
    require(sha(ds/'poses.json')==meta['poses_sha256'], 'pose inventory changed')
    poses=read(ds/'poses.json')
    expected = training_stops(base, phase)
    require(meta['train_stops'] == expected and list(TEST[phase]) == meta['heldout_stops'], 'split drift')
    require([r['stop'] for r in poses if r['cam']=='wrist'] == expected and
            {r['stop'] for r in poses} == set(expected) and not set(expected) & stops, 'pose leakage')
    require(set(read(ds/'split.json')['train'])=={r['name'] for r in poses}, 'training split changed')
    trained={x for r in poses for x in r['raw_sha256'].values()}
    gen=renderer(ply)
    wm=load(out/'wrist_valid.png')>0
    with np.load(out/'fixed_reference.npz') as f:
        fm=(f['color'],f['z'])
    records=[]
    dest=out/'verify'
    dest.mkdir(exist_ok=False)
    save(dest/'freeze.json',dict(model=model,registration_sha256=meta['registration_sha256'],test=sorted(stops),
         rule='fixed iteration 18000, no test exposure fit, measured static RGB mask independent of prediction'))
    cams=['wrist']+(['fixed'] if reg['passed'] else [])
    for i in sorted(stops):
        for cam in cams:
            name=f'{cam}_{i:03d}'
            d=record(base,phase,i,cam)
            t=rigid(d['T_base_camera'] if cam=='wrist' else reg['T_base_fixed'])
            if cam=='wrist':
                require(sha(Path(d['color'])) not in trained, 'duplicate wrist RGB in training')
            k,gt,depth,mask=rectify(d,valid(d,cam,wm if cam=='wrist' else fm))
            pred,z,alpha=gen(t,k)
            result=metric(gt,pred,depth,z,alpha,mask)
            records.append(dict(phase=phase,stop=i,cam=cam,**result))
            write(dest/(name+'_real.png'),gt)
            write(dest/(name+'_pred.png'),pred)
            write(dest/(name+'_valid.png'),mask.astype('uint8')*255)
            np.savez_compressed(dest/(name+'_depth.npz'),measured=depth,rendered=z,alpha=alpha)
    with (dest/'per_frame.csv').open('x',newline='') as f:
        csvout=csv.DictWriter(f,list(records[0]));csvout.writeheader();csvout.writerows(records)
    summary={}
    for cam in cams:
        rr=[r for r in records if r['cam']==cam]
        a={'frames':len(rr)}
        for metric_name in ('psnr_db','depth_coverage','z_median_mm','z_p90_mm'):
            values=[r[metric_name] for r in rr if r[metric_name] is not None]
            a[metric_name]=float(np.mean(values)) if values else None
        summary[cam]=a
    result=dict(status='scored',phase=phase,model=model,heldout_stops=sorted(stops),
                fixed_used=reg['passed'],summary=summary,per_frame_sha256=sha(dest/'per_frame.csv'),
                scope='per-frame static-region means, fixed frames are repeated exposures, no motion or accuracy certification')
    save(dest/'result.json',result)
    print(result)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--gpu',type=int,choices=(0,1),required=True)
    a=parser.parse_args()
    os.environ['CUDA_VISIBLE_DEVICES']=str(a.gpu)
    cv2.setNumThreads(2)
    verify(a.base.resolve(),a.out.resolve())
