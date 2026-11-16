from pathlib import Path
import cv2,numpy as np,json
p=Path('/data/user/TwinAligner/project/auto_collect/demo/261115/video_multiview');a=json.loads((p.parent/'capture_20261115_073136_utc/261115_photo_scan_plan/photo_board_anchor.json').read_text());old=cv2.imread(str(p.parent/'261115_recon_desktop.jpg'),0);new=cv2.imread(str(p/'frames/000000.png'),0);H=np.array(a['H_photo_from_board_xy']);b=json.loads((p/'board_detections.json').read_text())[0];obj=np.mgrid[0:11,0:8].T.reshape(-1,2)*.01;Hv,_=cv2.findHomography(obj,np.array(b['corners_px']));det=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000));cs,ids,_=det.detectMarkers(cv2.resize(old,None,fx=2,fy=2));mask=np.zeros_like(old)
for c in cs:cv2.fillConvexPoly(mask,np.round(c.reshape(4,2)/2).astype('int32'),255)
flip=np.array([[-1,0,.1],[0,-1,.07],[0,0,1.]])
r=[]
for name,F in [('normal',np.eye(3)),('flip180',flip)]:
 warp=Hv@F@np.linalg.inv(H);pred=cv2.warpPerspective(old,warp,(1280,720));m=cv2.warpPerspective(mask,warp,(1280,720))>200;val=float(np.corrcoef(pred[m],new[m])[0,1]) if m.sum()>50 else None;r.append({'ordering':name,'marker_template_pixels':int(m.sum()),'image_intensity_correlation':val})
(p/'board_order_validation.json').write_text(json.dumps(r,indent=2));print(r)
