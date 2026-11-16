from pathlib import Path
import cv2,numpy as np,json
p=Path('/data/user/TwinAligner/project/auto_collect/demo/261115/video_multiview');out=p/'replan_2f85';out.mkdir(exist_ok=True);d=np.load(p/'aligned_multiview_current_base.npz');names=json.loads((p/'da3_sources.json').read_text())['frames'];H,W=d['depth_m'].shape[1:];y,x=np.mgrid[:H,:W];allpts=[];report=[];polys={'000000':[[742,330],[824,348],[821,397],[782,424],[745,402]],'000024':[[798,318],[890,340],[891,386],[841,414],[800,385]]};panels=[]
for i,name in enumerate(names):
 stem=Path(name).stem;mp=p/'masks'/(stem+'_support.png')
 if not mp.exists():continue
 raw=cv2.imread(str(mp),0);mask=raw.copy()
 if stem in polys:cv2.fillPoly(mask,[np.array(polys[stem])],0)
 cv2.imwrite(str(out/(stem+'_support_reviewed.png')),mask)
 im=cv2.imread(str(p/'frames'/name));im[mask>0]=(im[mask>0]*.5+np.array([0,0,127])).astype(np.uint8)
 if stem in polys:cv2.polylines(im,[np.array(polys[stem])],True,(0,255,255),2)
 panels.append(cv2.resize(im,(504,280)));K=d['K'][i];C=d['T_base_camera'][i];z=d['depth_m'][i];ray=np.stack([(x-K[0,2])/K[0,0],(y-K[1,2])/K[1,1],np.ones_like(x)],-1);xyz=ray*z[...,None]@C[:3,:3].T+C[:3,3];good=(cv2.resize(mask,(W,H),interpolation=0)>0)&(d['conf'][i]>1.3)&(z>.2)&(z<2.5);allpts.append(xyz[good]);report.append({'frame':name,'removed_mask_pixels':int(((raw>0)&(mask==0)).sum()),'kept_points':int(good.sum())})
np.savez_compressed(out/'reviewed_support.npz',xyz_base_m=np.concatenate(allpts));cv2.imwrite(str(out/'support_reviewed.jpg'),np.concatenate([np.concatenate(panels[j:j+2],1) for j in range(0,len(panels),2)],0));(out/'support_revision.json').write_text(json.dumps({'method':'Remove only visually identified wrist-mounted white camera bracket from support mask in frames 0 and 24; preserve all other support geometry and 7cm uncertainty padding','exclusion_polygons_px':polys,'views':report},indent=2))
