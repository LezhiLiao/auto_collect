from pathlib import Path
import json,copy,collections,time,hashlib
import numpy as np,yaml
from safe_robot_model import Robot,ROOT
OUT=ROOT/'outputs';RUN=ROOT.parents[1];cfg=yaml.safe_load((ROOT/'config.yaml').read_text());budget=int(yaml.safe_load((RUN/'config.yaml').read_text())['photos']['background']);assert budget==cfg['selection']['target_capture_views']
source_path=ROOT.parent/'background_v4/outputs/camera_scan_plan.json';source=json.loads(source_path.read_text());views=source['captures'];patches=source['patches'];quota=cfg['selection']['region_capture_targets'];assert sum(quota.values())==budget
N=len(views);coverage=np.zeros((N,len(patches)),bool)
for i,v in enumerate(views):coverage[i,v['visible_patches']]=True
matrices=np.array([v['T_base_camera'] for v in views]);features=np.concatenate([matrices[:,:3,3]/.15,matrices[:,:3,0]*.5,matrices[:,:3,2]],axis=1)
weights=np.array([5. if p['region']=='operation_area' else 1. for p in patches])/np.sqrt(np.maximum(1,coverage.sum(0)))
chosen=[];used=set();counts=np.zeros(len(patches),int);nearest=np.full(N,np.inf);region_count=collections.Counter()
def add(i):
 chosen.append(i);used.add(i);region_count[views[i]['region']]+=1;counts[:]+=coverage[i];delta=features-features[i];nearest[:]=np.minimum(nearest,np.sum(delta*delta,axis=1))
# Preserve observable surfaces first, then spread the remaining viewpoints in position and orientation.
while len(chosen)<budget:
 options=[i for i,v in enumerate(views) if i not in used and region_count[v['region']]<quota[v['region']]]
 gains=coverage[options]@((counts==0)*weights)
 if max(gains)<=0:break
 tie=np.zeros(len(options)) if not chosen else np.sqrt(nearest[options])*1e-6
 add(options[int(np.argmax(gains+tie))])
set_cover_views=len(chosen)
for region,target in quota.items():
 while region_count[region]<target:
  options=[i for i,v in enumerate(views) if v['region']==region and i not in used]
  gain=(coverage[options]/(counts+1)).sum(1);score=np.sqrt(nearest[options])+.04*gain
  add(options[int(np.argmax(score))])
selected=sorted(chosen);assert len(selected)==len(set(selected))==budget
robot=Robot();caps=[copy.deepcopy(views[i]) for i in selected]
for j,(i,v) in enumerate(zip(selected,caps)):v['source_500_sequence']=i;v['sequence']=j;assert robot.check(np.array(v['q_rad']))[0]
def concat(parts):
 out=[]
 for part in parts:
  for q in part:
   q=np.array(q)
   if not out or np.max(abs(q-out[-1]))>1e-10:out.append(q)
 return out
legs=[];t0=time.time()
for j,(a,b) in enumerate(zip(selected[:-1],selected[1:])):
 old=concat([l['control_q_rad'] for l in source['legs'][a:b]])
 assert np.max(abs(old[0]-caps[j]['q_rad']))<1e-8 and np.max(abs(old[-1]-caps[j+1]['q_rad']))<1e-8
 if robot.edge(old[0],old[-1])[0]:path=[old[0],old[-1]];method='checked_300_shortcut'
 else:
  path=[old[0]];cursor=0
  while cursor<len(old)-1:
   next_i=len(old)-1
   while next_i>cursor+1 and not robot.edge(old[cursor],old[next_i])[0]:next_i-=1
   assert robot.edge(old[cursor],old[next_i])[0]
   path.append(old[next_i]);cursor=next_i
  method='retained_checked_detour'
 legs.append({'from_sequence':j,'to_sequence':j+1,'method':method,'control_q_rad':[q.tolist() for q in path]})
 if (j+1)%50==0:print('SHORTENED',j+1,'/',budget-1,flush=True)
dense=[{'q_rad':caps[0]['q_rad'],'camera_position_m':np.array(caps[0]['T_base_camera'])[:3,3].tolist(),'capture_sequence':0}];indices=[0]
for j,leg in enumerate(legs):
 for qa,qb in zip(leg['control_q_rad'][:-1],leg['control_q_rad'][1:]):
  qa=np.array(qa);qb=np.array(qb);n=max(2,int(np.ceil(np.max(abs(qb-qa))/.005))+1)
  for fraction in np.linspace(0,1,n)[1:]:
   q=qa+(qb-qa)*fraction;ok,detail=robot.check(q);assert ok,(j,detail);dense.append({'q_rad':q.tolist(),'camera_position_m':robot.camera_pose()[:3,3].tolist(),'capture_sequence':None})
 dense[-1]['capture_sequence']=j+1;indices.append(len(dense)-1)
seen=[set() for _ in patches];counts=np.zeros(len(patches),int)
for v in caps:
 for i,b in zip(v['visible_patches'],v['direction_bins']):seen[i].add(b);counts[i]+=1
cov={};comparison={}
for region in sorted(set(p['region'] for p in patches)):
 ids=[i for i,p in enumerate(patches) if p['region']==region];req=cfg['selection']['focus_direction_bins'] if region=='operation_area' else cfg['selection']['secondary_direction_bins']
 cov[region]=dict(proxy_samples=len(ids),samples_seen=int(sum(counts[i]>0 for i in ids)),coverage_fraction=float(np.mean(counts[ids]>0)),samples_seen_from_3_direction_bins=sum(len(seen[i])>=3 for i in ids),samples_meeting_direction_goal=sum(len(seen[i])>=req for i in ids),direction_goal=req,unseen_patch_indices=[i for i in ids if counts[i]==0],capture_views_aimed_at_region=sum(v['region']==region for v in caps),capture_views_containing_region=sum(any(patches[i]['region']==region for i in v['visible_patches']) for v in caps))
 comparison[region]={'visible_proxy_samples_500':source['coverage'][region]['samples_seen'],'visible_proxy_samples_300':cov[region]['samples_seen'],'three_direction_samples_500':source['coverage'][region]['samples_seen_from_3_direction_bins'],'three_direction_samples_300':cov[region]['samples_seen_from_3_direction_bins']}
coords=np.array([p['camera_position_m'] for p in dense]);table=json.loads((ROOT/'inputs/scene_background.json').read_text())['frame']['table_surface_z_m'];cap_z=matrices[selected,2,3]-table
summary=dict(status='offline_connected_background_preview',candidate_view_groups=N,feasible_view_groups=N,selected_before_connection=budget,planned_capture_views=budget,unconnected=0,path_configuration_samples=len(dense),camera_path_length_m=float(np.linalg.norm(np.diff(coords,axis=0),axis=1).sum()),connections=dict(collections.Counter(l['method'] for l in legs)),camera_height_above_table_m=[float(coords[:,2].min()-table),float(coords[:,2].max()-table)],capture_camera_height_above_table_m=[float(cap_z.min()),float(cap_z.max())],capture_priority_counts=dict(region_count),elapsed_s=time.time()-t0)
plan=copy.deepcopy(source)
for key in ['entry','exit','execution_waypoints','motion_policy','motion_policy_sha256','timing','parking_q_rad','parking_added_wrist3_turns','route_optimization','approval']:plan.pop(key,None)
plan.update(schema_version='background_300_subset_v5',summary=summary,config=cfg,captures=caps,legs=legs,path_dense=dense,capture_dense_indices=indices,coverage=cov,patch_view_counts=counts.tolist(),patch_direction_bin_counts=[len(s) for s in seen],unconnected_views=[],replaced_proposals=[],replacement_views=[],hardware_execution=False)
entry=concat([source['entry']['control_q_rad']]+[l['control_q_rad'] for l in source['legs'][:selected[0]]])
exit_path=concat([l['control_q_rad'] for l in source['legs'][selected[-1]:]]+[source['exit']['control_q_rad']])
plan['source_500_sha256']=hashlib.sha256(source_path.read_bytes()).hexdigest();plan['prechecked_entry_fallback']=[q.tolist() for q in entry];plan['prechecked_exit_fallback']=[q.tolist() for q in exit_path]
plan['reduction']={'source_views':500,'target_views':budget,'surface_cover_selection_views':set_cover_views,'method':'same-region budgets; preserve observable proxy surfaces first; farthest camera pose/orientation fill; checked path shortcuts','region_coverage_comparison':comparison}
(OUT/'camera_scan_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n');(OUT/'coverage_report.json').write_text(json.dumps({'summary':summary,'regions':cov,'unconnected':[]},indent=2));(OUT/'budget_reduction_report.json').write_text(json.dumps(plan['reduction'],indent=2));print('300_SUBSET_READY',json.dumps({'counts':dict(region_count),'coverage':comparison,'samples':len(dense)}),flush=True)
