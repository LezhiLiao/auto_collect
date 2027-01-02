"""Translate optional Gaussian pieces and render a deterministic training-view smoke check."""
import argparse
import json
import os
from pathlib import Path
import shlex
import sys

import numpy as np
from reconstruction.geometry import training
from reconstruction.register_fixed import require, rigid, save, sha
from reconstruction.verify_scene import renderer, write
from reconstruction.build_scene import read
from derived.export_assets import finite_subset, translate, vertices, write as write_ply


def compose(run, assets, dest, offsets, omit):
    source=assets/'extraction.json'
    index=read(source)
    bg=run/'background/scene'
    obj=run/'objects/scene'
    train=[r for r in training(obj) if r['cam']=='wrist']
    training(bg)
    b=read(bg/'model.json')
    path=Path(b['ply'])
    require(path==bg/'model/point_cloud/iteration_18000/point_cloud.ply' and b['sha256']==sha(path),'wrong empty checkpoint')
    require(index['source_model']==read(obj/'model.json'),'object checkpoint identity')
    labels={a['label'] for a in index['assets']}
    require(set(offsets)<=labels and set(omit)<=labels and not set(omit).intersection(offsets),'unknown or omitted label')
    dest.mkdir(parents=True,exist_ok=False)
    base,_,finite=finite_subset(vertices(path),b,dest)
    empty_path=path
    if finite['excluded']:
        empty_path=dest/'empty_finite.ply'
        write_ply(empty_path,base)
    assembled=[base]
    poses={}
    used=set()
    for a in index['assets']:
        if a['label'] in omit:
            continue
        src=Path(a['ply'])
        require(sha(src)==a['sha256'],'asset hash mismatch')
        v=vertices(src)
        require(v.dtype==base.dtype and len(v)==a['gaussians'],'incompatible Gaussian properties')
        require(all(np.isfinite(v[k]).all() for k in v.dtype.names),'invalid derived rows')
        with np.load(a['association']) as z:
            rows=set(z['gs_source_row'].tolist())
        require(len(rows)==len(v) and not used.intersection(rows),'source Gaussian reused')
        used.update(rows)
        pose=rigid(a['T_base_asset'])
        shift=np.asarray(offsets.get(a['label'],[0.,0.,0.]),float)
        require(shift.shape==(3,) and np.isfinite(shift).all(),'offsets in metres')
        pose[:3,3]+=shift
        require(np.allclose(pose[:3,:3],np.eye(3)),'rotation requires SH and covariance transformation')
        poses[a['key']]=pose.tolist()
        assembled.append(translate(v,pose[:3,3]))
    merged=dest/'scene.ply'
    write_ply(merged,np.concatenate(assembled))
    require(len(vertices(merged))==len(base)+len(used),'composition row count')
    # Both states use the same original training cameras. No reference image is used for selection.
    frames=[train[i] for i in np.linspace(0,len(train)-1,5).round().astype(int)]
    empty,composite=renderer(empty_path),renderer(merged)
    checks=[]
    for frame in frames:
        t,k=rigid(frame['T_base_camera']),np.array(frame['K'])
        e,_,_=empty(t,k)
        c,z,alpha=composite(t,k)
        require(np.isfinite(z).all() and np.isfinite(alpha).all(),'nonfinite renderer output')
        delta=np.abs(e.astype('i')-c.astype('i')).max(2)
        name=frame['name']
        write(dest/(name+'_empty.png'),e)
        write(dest/(name+'_composite.png'),c)
        checks.append(dict(name=name,stop=frame['stop'],changed_pixels_gt2=int((delta>2).sum()),
                           mean_abs_8bit=float(delta.mean()),composite_path=str(dest/(name+'_composite.png'))))
    passed=bool(used) and any(row['changed_pixels_gt2']>100 for row in checks)
    result=dict(scope='Training camera smoke check, no held-out scoring or material calibration.',
        passed=passed,source_sha256=sha(source),source_script_sha256=sha(Path(__file__)),
        command=shlex.join([sys.executable,'-B','-m','derived.compose_assets',*sys.argv[1:]]),
        empty=b,empty_render_source=str(empty_path),empty_render_sha256=sha(empty_path),finite_audit=finite,empty_gaussians=len(base),asset_gaussians=len(used),
        poses=poses,offsets_m=offsets,omitted=omit,render_checks=checks,composite=str(merged),composite_sha256=sha(merged))
    save(dest/'result.json',result)
    print('render check',passed,[r['changed_pixels_gt2'] for r in checks],flush=True)
    require(passed,'no visible object contribution')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run',type=Path,default=Path('runs/fresh'))
    ap.add_argument('--assets',type=Path,default=Path('runs/fresh/assets'))
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--offsets',type=Path,help='JSON mapping each exported label to a translation [x,y,z] in metres')
    ap.add_argument('--omit',nargs='*',default=[])
    ap.add_argument('--gpu',type=int,choices=(0,1),required=True)
    a=ap.parse_args()
    os.environ['CUDA_VISIBLE_DEVICES']=str(a.gpu)
    compose(a.run.resolve(),a.assets.resolve(),a.out.resolve(),read(a.offsets) if a.offsets else {},a.omit)
