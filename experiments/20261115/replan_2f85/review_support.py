from pathlib import Path
import cv2,numpy as np,json
p=Path('/data/user/TwinAligner/project/auto_collect/demo/261115/video_multiview');d=np.load(p/'aligned_multiview_current_base.npz');names=json.loads((p/'da3_sources.json').read_text())['frames'];panels=[];H,W=d['depth_m'].shape[1:];y,x=np.mgrid[:H,:W];cam=np.array([.05064511,-.49912082,.25687735]);reports=[]
for i,name in enumerate(names):
 maskp=p/'masks'/(Path(name).stem+'_support.png')
 if not maskp.exists():continue
 K=d['K'][i];C=d['T_base_camera'][i];z=d['depth_m'][i];ray=np.stack([(x-K[0,2])/K[0,0],(y-K[1,2])/K[1,1],np.ones_like(x)],-1);xyz=ray*z[...,None]@C[:3,:3].T+C[:3,3];mask=cv2.resize(cv2.imread(str(maskp),0),(W,H),interpolation=0)>0;good=mask&(d['conf'][i]>1.3)&(z>.2)&(z<2.5);dist=np.linalg.norm(xyz-cam,axis=-1);sus=good&(dist<.16);im=cv2.imread(str(p/'frames'/Path(name).name));im=cv2.resize(im,(W,H));im[mask]=(im[mask]*.5+np.array([0,0,127])).astype(np.uint8);im[sus]=[0,255,255];cv2.putText(im,Path(name).stem+' near='+str(sus.sum()),(8,20),0,.5,(255,255,255),1);panels.append(im);reports.append({'frame':name,'support_points':int(good.sum()),'within_16cm_of_live_wrist':int(sus.sum()),'minimum_m':float(dist[good].min())})
cv2.imwrite(str(p/'support_live_conflict_review.jpg'),np.concatenate([np.concatenate(panels[j:j+2],axis=1) for j in range(0,len(panels),2)],axis=0));(p/'support_live_conflict_review.json').write_text(json.dumps(reports,indent=2));print(json.dumps(reports,indent=2))
