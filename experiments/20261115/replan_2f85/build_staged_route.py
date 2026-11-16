from planning_utils import *
recover=json.load(open(p/'recovery_candidates.json'));choice=next(v for v in recover['candidates'] if v['direct_onward_pass']);stage=np.array(choice['q_rad']);valid=[];rejected=[]
for i,v in enumerate(plan['views']):
 ok,why,detail=m.check(np.array(v['q_rad']))
 (valid if ok else rejected).append({'source_index':i,**v,**({} if ok else {'rejection':why,'detail':detail})})
route=[{'kind':'staging','q_rad':stage.tolist()}];audits=[];bridges=[];remaining=valid.copy();capture_count=0
while remaining:
 a=np.array(route[-1]['q_rad']);found=None
 # Prefer original next order, then nearest reachable waypoint; don't preserve invalid old edges.
 order=[0]+sorted(range(1,len(remaining)),key=lambda j:np.linalg.norm(a-np.array(remaining[j]['q_rad'])))
 for j in order:
  b=np.array(remaining[j]['q_rad']);ok,detail=leg(a,b)
  if ok:found=j;break
 if found is None:
  # Retrace already checked edges until a branch reaches an unvisited endpoint.
  branch=None
  for anchor in range(len(route)-2,-1,-1):
   aa=np.array(route[anchor]['q_rad'])
   for j in sorted(range(len(remaining)),key=lambda j:np.linalg.norm(aa-np.array(remaining[j]['q_rad']))):
    ok,dd=leg(aa,np.array(remaining[j]['q_rad']))
    if ok:branch=(anchor,j,dd);break
   if branch:break
  if branch is None:
   print('Disconnected remaining',len(remaining),flush=True);break
  anchor,found,detail=branch
  retrace=[dict(v,kind='transit') for v in route[anchor:-1]][::-1]
  for v in retrace:
   ok,dd=leg(np.array(route[-1]['q_rad']),np.array(v['q_rad']));assert ok
   route.append(v);audits.append(dd)
 v=remaining.pop(found);route.append({'kind':'capture',**v});audits.append(detail);capture_count+=1
 if capture_count%10==0:print('connected',capture_count,flush=True)
coverage={}
for v in route[1:]:
 if v['kind']=='capture':coverage.setdefault(v['target'],[]).append(v)
cov={k:{'capture_views':len(vv),'azimuth_sectors_of_12':len(set(v['azimuth_deg'] for v in vv if v['elevation_deg']<90)),'elevation_levels_deg':sorted(set(v['elevation_deg'] for v in vv))} for k,vv in coverage.items()}
r={'initial_state':state,'staging_q_rad':stage.tolist(),'staging_tcp_offset_base_m':choice['tcp_offset_base_m'],'initial_to_staging_status':'PROPOSAL ONLY: current pose penetrates uncertainty-expanded support envelope; monotonic separation improves but initial safety threshold fails','initial_min_support_clearance_after_7cm_padding_m':recover['initial_clearance_m'],'initial_to_staging_candidate_audit':choice['recovery_audit'],'initial_to_staging_pass':False,'route_from_staging':route,'segment_audits':audits,'capture_stops':capture_count,'rejected_views':rejected,'unconnected_views':remaining,'coverage':cov,'motion_commands_sent':False,'real_execution_ready':False,'model_notes':'2F85 nominal fully-open mesh component capsules +15mm and 2.5mm sampling allowance; 75mm camera bracket sphere unchanged; full 70mm support uncertainty padding unchanged; support masks exclude only visually confirmed wrist bracket pixels. Initial exit is not approved; cable sweep remains incomplete.'}
(p/'replanned_trajectory.json').write_text(json.dumps(r,indent=2));print('SAVED',capture_count,'rejected',len(rejected),'unconnected',len(remaining),flush=True)
