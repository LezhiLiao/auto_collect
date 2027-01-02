"""Downstream, training-only extraction of translation-ready Gaussian surface candidates."""
import argparse
import json
from pathlib import Path
import shlex
import sys
from collections import defaultdict
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse.csgraph import connected_components
from plyfile import PlyData, PlyElement

from reconstruction.build_scene import read
from reconstruction.geometry import training
from reconstruction.register_fixed import require, save, sha
from evaluation.label_changes import observed_views

POLICY = dict(voxel_m=.0035, minimum_empty_gap_m=.007, minimum_behind=3, behind_over_same_strict=3,
    radius_m=.009, min_samples=30, name_fraction=.80, min_gs_opacity=.05, max_gs_scale_m=.02,
    nearest_m=.006, third_neighbor_m=.009, min_gs_gap_from_background_m=.0035,
    min_gaussians=30, min_coverage=.30, coverage_distance_m=.01, min_wrist_supporting_views=3)


def vertices(path):
    return PlyData.read(str(path))['vertex'].data


def write(path, v):
    PlyData([PlyElement.describe(v, 'vertex')], text=False,byte_order='<').write(str(path))


def xyz(v):
    return np.column_stack([v[k] for k in 'xyz'])


def translate(v, shift):
    result = v.copy()
    for k,d in zip('xyz',shift):
        result[k] = v[k].astype(float)+d
    return result


def point_components(run):
    changes=run/'changes'
    ann=read(changes/'annotation/result.json')
    with np.load(changes/'evidence.npz') as x:
        m=x['changed']
        p=x['xyz'][m]
        behind,same=x['behind'][m],x['same'][m]
    with np.load(changes/'annotation/labels.npz') as a:
        label,small,large=a['label'],a['small_board'],a['large_board']
    require(len(p)==ann['total']==len(label),'mismatched change evidence')
    with np.load(run/'background/scene/fusion.npz') as f:
        spatial=cKDTree(f['xyz'])
    valid=(~small)&(behind>=POLICY['minimum_behind'])&(behind>same*POLICY['behind_over_same_strict'])
    valid &= spatial.query(p)[0] >= POLICY['minimum_empty_gap_m']
    core=p[valid]
    tree=cKDTree(core)
    count,c=connected_components(tree.sparse_distance_matrix(tree,POLICY['radius_m']),directed=False)
    names=list(ann['names'])
    groups=defaultdict(list)
    parts={}
    tiny=0
    for i,n in enumerate(np.bincount(c)):
        if n < POLICY['min_samples']:
            tiny+=int(n)
            continue
        region=c==i
        votes=np.bincount(label[valid][region]+1,minlength=len(names)+1)
        j=int(votes[1:].argmax())
        merged=bool((votes[1:]>=POLICY['min_samples']).sum()>1)
        tag=names[j] if votes[j+1]>=POLICY['name_fraction']*n and not merged else None
        parts[i]=dict(component=i,points=int(n),label=tag,merged=merged,
                      votes=dict(zip(['unmatched']+names,votes.tolist())),large_board_overlap=int(large[valid][region].sum()) if ann['large_board_pose_available'] else None)
        if tag:
            groups[tag].append(i)
    summary=dict(raw_points=len(p),core_points=len(core),core_components=int(count),small_board_excluded=int(small.sum()),
                 large_board_points_in_core=int(large[valid].sum()) if ann['large_board_pose_available'] else None,points_in_tiny_components=tiny,
                 components=list(parts.values()),names={name:dict(component_ids=groups[name],
                    split=len(groups[name])>1,unmatched=not groups[name]) for name in names})
    return summary,parts,tree,c,spatial,np.flatnonzero(valid)


def finite_subset(vertices_all, spec, dest):
    fields=vertices_all.dtype.names
    bad=np.stack([~np.isfinite(vertices_all[k]) for k in fields],1)
    ok=~bad.any(1)
    orig=np.flatnonzero(ok)
    dropped=np.flatnonzero(~ok)
    np.savez_compressed(dest/'excluded_rows.npz',rejected_source_row=dropped)
    info=dict(source=spec,total=int(len(ok)),kept=int(ok.sum()),excluded=len(dropped),
              excluded_fraction=float((~ok).mean()),fields_checked=list(fields),
              nonfinite_by_field={k:int(n) for k,n in zip(fields,bad.sum(0)) if n},
              excluded_index=str(dest/'excluded_rows.npz'),index_sha256=sha(dest/'excluded_rows.npz'),
              rule='All stored fields must be finite. Downstream only. Source and primary scores unchanged.')
    save(dest/'finite_audit.json',info)
    require(len(orig)>0,'no finite Gaussians')
    return vertices_all[ok],orig,info


def extract(run, dest):
    obj=run/'objects/scene'
    train=training(obj)
    training(run/'background/scene')
    spec=read(obj/'model.json')
    file=Path(spec['ply'])
    require(file==obj/'model/point_cloud/iteration_18000/point_cloud.ply' and spec['sha256']==sha(file),'wrong object checkpoint')
    dest.mkdir(exist_ok=False,parents=True)
    model,source_rows,finite=finite_subset(vertices(file),spec,dest)
    positions=xyz(model)
    summary,parts,tree,c,empty,raw_idx=point_components(run)
    d,ii=tree.query(positions,k=3)
    owner=c[ii[:,0]]
    scale=np.column_stack([model['scale_'+str(i)] for i in range(3)])
    accept=(d[:,0]<=POLICY['nearest_m'])&(d[:,2]<=POLICY['third_neighbor_m'])&(c[ii]==owner[:,None]).all(1)
    accept &= (empty.query(positions)[0]>=POLICY['min_gs_gap_from_background_m'])
    accept &= model['opacity']>=np.log(POLICY['min_gs_opacity']/(1-POLICY['min_gs_opacity']))
    accept &= scale.max(1)<=np.log(POLICY['max_gs_scale_m'])
    require(np.isfinite(positions).all(),'nonfinite source')
    assets=[]
    for i,rec in parts.items():
        name=rec['label']
        rec['exported']=False
        if not name:
            rec['decision']='ambiguous_or_unmatched'
            continue
        source=tree.data[c==i]
        center=np.median(source,axis=0)
        idx=np.flatnonzero(accept & (owner==i))
        coverage=float((cKDTree(positions[idx]).query(source)[0]<=POLICY['coverage_distance_m']).mean()) if len(idx) else 0.
        views=observed_views(obj,train,source,center)
        rec.update(gaussians=len(idx),coverage=coverage,training_support=views)
        if len(idx)<POLICY['min_gaussians'] or coverage<POLICY['min_coverage'] or views['wrist_views_ge30_points']<POLICY['min_wrist_supporting_views']:
            rec['decision']='insufficient_spatial_or_view_support'
            continue
        fragment=summary['names'][name]['split']
        key=f'{name}_fragment_{i}' if fragment else name
        require(key.isidentifier(),'bad asset key')
        folder=dest/key
        folder.mkdir()
        local=translate(model[idx],-center)
        path=folder/'gaussians_local.ply'
        write(path,local)
        restored=translate(vertices(path),center)
        error=float(abs(xyz(restored)-positions[idx]).max())
        require(error<1.e-6,'coordinate round trip')
        for field in local.dtype.names:
            if field not in ('x','y','z'):
                require(np.array_equal(restored[field],model[field][idx]),field)
        np.savez_compressed(folder/'association.npz',gs_source_row=source_rows[idx],changed_source_row=raw_idx[c==i],
                            nearest_distance_m=d[idx,0],third_distance_m=d[idx,2])
        T=np.eye(4)
        T[:3,3]=center
        item=dict(key=key,label=name,component=i,fragment=fragment,coordinate_system='metres, aligned with base axes',
                  T_base_asset=T.tolist(),gaussians=len(idx),source_points=len(source),position_roundtrip_m=error,
                  coverage=coverage,ply=str(path),sha256=sha(path),association=str(folder/'association.npz'))
        save(folder/'pose.json',item)
        assets.append(item)
        rec.update(exported=True,decision='partial_fragment' if fragment else 'observed_surface')
    summary.update(policy=POLICY,finite_audit=finite,assets=assets,source_model=spec,
                   input_change_sha256=sha(run/'changes/evidence.npz'),input_label_sha256=sha(run/'changes/annotation/labels.npz'),
                   source_script=sha(Path(__file__)),command=shlex.join([sys.executable,'-B','-m','derived.export_assets',*sys.argv[1:]]),
                   scope='Only new training data. Coarse regions vote on already segmented components. '
                         'Translation-only, baked radiance. Not a complete surface, calibrated lighting, BRDF or physical model.')
    save(dest/'extraction.json',summary)
    print('export',[(r['key'],r['gaussians']) for r in assets],flush=True)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args()
    extract(a.run.resolve(),a.out.resolve())
