from pathlib import Path
import json,numpy as np,hashlib,datetime
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'planning/objects/outputs'
p=json.loads((OUT/'execution_plan.json').read_text());k=json.loads((ROOT/'planning/objects/inputs/controller_kinematics.json').read_text())['kinematics_info']
def jacobians(qs):
 qs=np.atleast_2d(qs);n=len(qs);T=np.tile(np.eye(4),(n,1,1));orig=[];axes=[]
 for i in range(6):
  orig.append(T[:,:3,3].copy());axes.append(T[:,:3,2].copy());th=qs[:,i]+k['DHtheta'][i];al=k['DHalpha'][i];aa=k['DHa'][i];d=k['DHd'][i];c,s=np.cos(th),np.sin(th);ca,sa=np.cos(al),np.sin(al)
  A=np.zeros((n,4,4));A[:,0,0]=c;A[:,0,1]=-s*ca;A[:,0,2]=s*sa;A[:,0,3]=aa*c;A[:,1,0]=s;A[:,1,1]=c*ca;A[:,1,2]=-c*sa;A[:,1,3]=aa*s;A[:,2,1]=sa;A[:,2,2]=ca;A[:,2,3]=d;A[:,3,3]=1;T=T@A
 origins=np.stack(orig,axis=1);axes=np.stack(axes,axis=1);linear=np.cross(axes,T[:,None,:3,3]-origins)
 return np.concatenate((linear/.4,axes),axis=2).transpose(0,2,1)
def quality(qs):
 sv=np.linalg.svd(jacobians(qs),compute_uv=False);return sv[:,-1],sv[:,0]/np.maximum(sv[:,-1],1e-15)
if __name__=='__main__':
 qs=np.array([x['q_rad'] for x in p['path_dense']]);small,cond=quality(qs);caps=np.array([x['q_rad'] for x in p['captures']]);cs,cc=quality(caps);qref=p['entry']['control_q_rad'][0][5]
 wp=np.array([p['measured_resume_start_q_rad']]+[w['q_rad'] for w in p['execution_waypoints']]);jumps=np.degrees(np.max(abs(np.diff(wp,axis=0)),axis=1));winding=np.degrees(qs[:,5]-qref)
 report={'source_plan_sha256':hashlib.sha256((OUT/'execution_plan.json').read_bytes()).hexdigest(),'characteristic_length_m':.4,'criterion':'scaled geometric Jacobian [Jv / 0.4m; Jw]; engineering planning margin, not a safety-rated limit','proposed_minimum_singular_value':.03,'minimum_singular_value':float(small.min()),'maximum_condition_number':float(cond.max()),'path_samples_below_margin':int((small<.03).sum()),'capture_views_below_margin':[int(x) for x in np.where(cs<.03)[0]],'wrist3_reference_rad':qref,'wrist3_offset_range_deg':[float(winding.min()),float(winding.max())],'planned_parking_wrist3_offset_deg':float(np.degrees(p['exit']['joint_winding_offset_rad'][5])),'largest_joint_step_deg':float(jumps.max()),'steps_over_45deg':int((jumps>45).sum()),'captured_27_minimum_singular_value':float(cs[:27].min()),'paused_state':json.loads((ROOT/'reports/user_pause.json').read_text())['device_state']['state'],'remaining_capture_views_inside_wrist3_window_150deg':int((abs(np.degrees(caps[27:,5]-qref))<=150).sum()),'remaining_views':len(caps)-27}
 (ROOT/'reports/singularity_winding_audit.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
