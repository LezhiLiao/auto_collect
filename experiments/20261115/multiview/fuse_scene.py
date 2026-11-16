from pathlib import Path
import numpy as np,json,cv2
from scipy.spatial import cKDTree
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path('/data/user/TwinAligner/project/auto_collect/demo/261115/video_multiview');d=np.load(p/'aligned_multiview.npz');names=json.loads((p/'da3_sources.json').read_text())['frames'];C=d['T_base_camera'];H,W=d['depth_m'].shape[1:];y,x=np.mgrid[:H,:W];target_names=['red_cube','green_cube','yellow_cube','green_plate','green_button','yellow_button','metal_hemisphere'];surfaces={};allxyz=[];allrgb=[];support_by_view={};report={}
for i,name in enumerate(names):
 depth=d['depth_m'][i];K=d['K'][i];ray=np.stack([(x-K[0,2])/K[0,0],(y-K[1,2])/K[1,1],np.ones_like(x)],axis=-1);xyz=(ray*depth[...,None])@C[i,:3,:3].T+C[i,:3,3];valid=(d['conf'][i]>1.3)&(depth>.2)&(depth<2.5)
 for label in target_names+['support','table','cables','robot']:
  path=p/'masks'/(Path(name).stem+'_'+label+'.png')
  if not path.exists():continue
  mask=cv2.resize(cv2.imread(str(path),0),(W,H),interpolation=cv2.INTER_NEAREST)>0;good=mask&valid
  if good.sum()<5:continue
  points=xyz[good];surfaces.setdefault(label,[]).append(points)
  if label=='support':support_by_view[name]=points
  if label in target_names+['table','support','robot']:
   allxyz.append(points[::3]);allrgb.append(d['images'][i][good][::3])
for label,clouds in surfaces.items():
 pts=np.concatenate(clouds);np.savez_compressed(p/(label+'_multiview_surface.npz'),xyz_base_provisional_m=pts);report[label]={'views':len(clouds),'points':len(pts),'median_provisional_base_m':np.median(pts,axis=0).tolist(),'p05_m':np.percentile(pts,5,axis=0).tolist(),'p95_m':np.percentile(pts,95,axis=0).tolist()}
tri=np.load(p/'support_triangulated_base_m.npy');support=np.concatenate(list(support_by_view.values()));dist=cKDTree(support).query(tri)[0] if len(tri) else np.array([]);cross=[]
for a,pts in support_by_view.items():
 others=np.concatenate([v for b,v in support_by_view.items() if b!=a]);dd=cKDTree(others).query(pts)[0];cross.append({'frame':a,'p50_m':float(np.median(dd)),'p95_m':float(np.percentile(dd,95))})
audit={'surfaces':report,'support_cross_view_nearest_surface_residuals':cross,'triangulated_support_to_predicted_surface_error_m_p50_p95':np.percentile(dist,[50,95]).tolist() if len(dist) else None,'coordinates':'PROVISIONAL OLD BASE; not usable for robot until refreshed board-to-base registration','hidden_volume_known':False};(p/'fusion_audit.json').write_text(json.dumps(audit,indent=2));np.savez_compressed(p/'fused_scene_provisional.npz',xyz=np.concatenate(allxyz),rgb=np.concatenate(allrgb));print(json.dumps(audit,indent=2))
