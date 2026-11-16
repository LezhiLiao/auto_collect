from pathlib import Path
import cv2,numpy as np,json
p=Path('/data/user/TwinAligner/project/auto_collect/demo/261115/video_multiview');cal=json.loads((p/'video_calibration.json').read_text());K=np.array(cal['K']);pose={r['file']:np.linalg.inv(np.array(r['T_base_camera']))[:3] for r in cal['rows']};names=['000000.png','000024.png','000048.png'];sift=cv2.SIFT_create(nfeatures=12000,contrastThreshold=.008,edgeThreshold=15);features={}
for name in names:
 im=cv2.imread(str(p/'frames'/name),0);mask=cv2.imread(str(p/'masks'/(Path(name).stem+'_support.png')),0)
 if mask is None:raise RuntimeError('support segmentation pending')
 mask=cv2.dilate(mask,np.ones((7,7),np.uint8));k,d=sift.detectAndCompute(im,mask);features[name]=(k,d)
pts=[];rows=[]
for i,j in [(0,1),(0,2),(1,2)]:
 ni,nj=names[i],names[j];ki,di=features[ni];kj,dj=features[nj]
 if di is None or dj is None:continue
 matches=cv2.BFMatcher().knnMatch(di,dj,k=2);good=[a for a,b in matches if a.distance<.75*b.distance];uv1=np.array([ki[m.queryIdx].pt for m in good]);uv2=np.array([kj[m.trainIdx].pt for m in good]);P1=K@pose[ni];P2=K@pose[nj]
 if len(good)==0:continue
 xx=cv2.triangulatePoints(P1,P2,uv1.T,uv2.T);xx=(xx[:3]/xx[3]).T;hom=np.c_[xx,np.ones(len(xx))];pr1=hom@P1.T;pr2=hom@P2.T;err=np.maximum(np.linalg.norm(pr1[:,:2]/pr1[:,2:]-uv1,axis=1),np.linalg.norm(pr2[:,:2]/pr2[:,2:]-uv2,axis=1));cam1=-pose[ni][:,:3].T@pose[ni][:,3];cam2=-pose[nj][:,:3].T@pose[nj][:,3];a=xx-cam1;b=xx-cam2;angle=np.rad2deg(np.arccos(np.clip(np.sum(a*b,axis=1)/np.linalg.norm(a,axis=1)/np.linalg.norm(b,axis=1),-1,1)));keep=(pr1[:,2]>.2)&(pr2[:,2]>.2)&(err<2)&(angle>1)&(angle<60)&(np.linalg.norm(xx,axis=1)<2)
 rows.append({'pair':[ni,nj],'ratio_matches':len(good),'accepted':int(keep.sum()),'baseline_m':float(np.linalg.norm(cam1-cam2)),'median_angle_deg':float(np.median(angle[keep])) if keep.any() else None,'median_reprojection_px':float(np.median(err[keep])) if keep.any() else None});pts.extend(xx[keep].tolist())
np.save(p/'support_triangulated_base_m.npy',np.array(pts).reshape(-1,3));report={'method':'SIFT on SAM3 support masks, calibrated multiview triangulation; not monocular model depth','pairs':rows,'accepted_points':len(pts),'depends_on':'board calibration/intrinsic assumptions and unchanged board-to-base transform','complete_obstacle_volume':False};(p/'support_triangulation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
