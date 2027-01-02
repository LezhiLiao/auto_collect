"""Measure the existing cumulative gates on the frozen object checkpoint and core points."""
from pathlib import Path
import csv
import argparse
import time
begin=time.time()
import numpy as np
from scipy.spatial import cKDTree
from derived.export_assets import read,vertices,xyz,point_components,require,sha,POLICY,save

parser=argparse.ArgumentParser()
parser.add_argument('--run',type=Path,required=True)
run=parser.parse_args().run.resolve()
asset_folder=run/'finite_assets'
e=read(asset_folder/'extraction.json')
out=run/'association_report'
out.mkdir(exist_ok=False)
spec=read(run/'objects/scene/model.json')
require(spec==e['source_model'] and sha(Path(spec['ply']))==spec['sha256'],'object identity')
require(e['policy']==POLICY,'policy drift')
v=vertices(Path(spec['ply']))
finite=np.logical_and.reduce([np.isfinite(v[k]) for k in v.dtype.names])
source_rows=np.flatnonzero(finite)
model=v[finite]
require(len(model)==e['finite_audit']['kept'],'finite selection')
summary,parts,tree,group,empty,_=point_components(run)
require(summary['core_points']==e['core_points'],'recomputed support')
pos=xyz(model)
d,ii=tree.query(pos,k=3)
owner=group[ii[:,0]]
scale=np.column_stack([model['scale_'+str(i)] for i in range(3)])
tests=[
    ('all_finite_10mm',np.ones(len(pos),dtype=bool)),
    ('nearest_core_owner',np.ones(len(pos),dtype=bool)),
    ('nearest_le_6mm',d[:,0]<=POLICY['nearest_m']),
    ('third_le_9mm',d[:,2]<=POLICY['third_neighbor_m']),
    ('three_same_component',(group[ii]==owner[:,None]).all(1)),
    ('empty_gap_ge_3p5mm',empty.query(pos)[0]>=POLICY['min_gs_gap_from_background_m']),
    ('opacity_ge_0p05',model['opacity']>=np.log(POLICY['min_gs_opacity']/(1-POLICY['min_gs_opacity']))),
    ('scale_le_20mm',scale.max(1)<=np.log(POLICY['max_gs_scale_m'])),
]
matrix=tree.sparse_distance_matrix(cKDTree(pos), POLICY['coverage_distance_m'],output_type='coo_matrix')
rows,cols=matrix.row,matrix.col
sizes=np.bincount(group)
records={i:dict(component=i,label=parts.get(i,{}).get('label'),points=int(n),
                eligible_size=bool(n>=POLICY['min_samples']),stages=[]) for i,n in enumerate(sizes)}
keep=np.ones(len(v[finite]),dtype=bool)
for j,(key,test) in enumerate(tests):
    keep &= test
    active=keep[cols]
    if j:active &= group[rows]==owner[cols]
    covered=np.bincount(group[np.unique(rows[active])],minlength=len(sizes))
    pairs=np.unique(group[rows[active]].astype('i8')*len(pos)+cols[active])
    counts=np.bincount(pairs//len(pos),minlength=len(sizes))
    for i,r in records.items():
        r['stages'].append(dict(step=key,covered=int(covered[i]),coverage=float(covered[i]/sizes[i]),gaussians=int(counts[i])))
for item in e['components']:
    if not item['label']:continue
    i=item['component']
    last=records[i]['stages'][-1]
    require(item['gaussians']==last['gaussians'] and abs(item['coverage']-last['coverage'])<1e-9,'final gate mismatch')
for item in e['assets']:
    idx=np.flatnonzero(keep&(owner==item['component']))
    with np.load(item['association']) as a:
        require(np.array_equal(source_rows[idx],a['gs_source_row']),'original source rows changed')
    q=vertices(item['ply'])
    require(sha(Path(item['ply']))==item['sha256'] and len(q)==len(idx),'piece mismatch')
    for k in q.dtype.names:
        if k not in ('x','y','z'):require(np.array_equal(q[k],model[k][idx]),'unexpected attribute')
    require(np.max(np.abs(xyz(q)+np.array(item['T_base_asset'])[:3,3]-pos[idx]))<1e-6,'pose mismatch')
with (out/'all_components.csv').open('x') as f:
    wr=csv.writer(f)
    wr.writerow(['component','label','points','eligible_size','step','covered','coverage','gaussians'])
    for i,r in records.items():
        for a in r['stages']:
            wr.writerow([i,r['label'],r['points'],r['eligible_size'],a['step'],a['covered'],a['coverage'],a['gaussians']])
t=time.time()
result=dict(scope='Post-hoc read-only diagnostic, excluded from trial. New object training geometry and raw 18k rows only. No heldout exposure or change to scores.',
            definition='Each stage counts unique retained Gaussian centers within 10 mm of at least one point in the component. Raw finite rows may occur in multiple components. The owner step requires the nearest core point to belong to this component. Later gates cumulate. Coverage counts a core point once if any retained center lies within 10 mm. Export validity gates are separate.',
            start=begin,end=t,elapsed_s=t-begin,policy=POLICY,source=spec,all_finite=int(finite.sum()),raw_total=len(finite),
            all_components=len(records),core_points=len(group),all_components_sha256=sha(out/'all_components.csv'),
            final_counts_and_source_rows_match=True,source_sha256=sha(Path(__file__)),
            components=[r for r in records.values() if r['eligible_size']])
save(out/'association.json',result)
print(result['elapsed_s'],len(records))
for r in result['components']:
    print(r['component'],r['label'],r['points'],[(a['covered'],a['gaussians']) for a in r['stages']])
