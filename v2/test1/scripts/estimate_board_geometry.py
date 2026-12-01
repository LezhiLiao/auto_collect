from pathlib import Path
import cv2,numpy as np,json
cv2.setNumThreads(4)
r=Path(__file__).resolve().parents[1]
d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
board=cv2.aruco.CharucoBoard((14,9),.02,.015,d)
obj=board.getObjPoints()
objects=[];pixels=[];records=[]
for key,stem in [('x','para_y_look_to_x+'),('y','parax_look_to_y+')]:
 det=json.loads((r/'outputs'/(stem+'_markers_full.json')).read_text())
 op=np.concatenate([obj[i] for i in det['ids']]).astype(np.float32)
 ip=np.asarray(det['corners'],np.float32).reshape(-1,2)
 H,mask=cv2.findHomography(op[:,:2],ip,cv2.RANSAC,4)
 valid=mask.ravel().astype(bool)
 objects.append(op[valid]);pixels.append(ip[valid])
 records.append(dict(view=key,stem=stem,homography=H.tolist(),board_points=op.tolist(),image_points=ip.tolist(),inliers=int(valid.sum())))
K=np.array([[5000.,0,2856.],[0,5000.,2142.],[0,0,1.]])
flags=cv2.CALIB_USE_INTRINSIC_GUESS|cv2.CALIB_FIX_PRINCIPAL_POINT|cv2.CALIB_FIX_ASPECT_RATIO|cv2.CALIB_ZERO_TANGENT_DIST
for n in ['CALIB_FIX_K1','CALIB_FIX_K2','CALIB_FIX_K3','CALIB_FIX_K4','CALIB_FIX_K5','CALIB_FIX_K6']:flags|=getattr(cv2,n)
rms,K,dist,rvecs,tvecs=cv2.calibrateCamera(objects,pixels,(5712,4284),K,np.zeros(5),flags=flags)
print('APPROX_K',K.tolist(),'RMS',rms)
flip=np.diag([1.,-1.,-1.])
for rec,rv,tv in zip(records,rvecs,tvecs):
 R=cv2.Rodrigues(rv)[0]@flip
 t=tv.ravel()
 rec.update(K=K.tolist(),R_world_to_camera=R.tolist(),t_world_to_camera=t.tolist(),camera_center=(-R.T@t).tolist(),forward_world=(R.T[:,2]).tolist(),world_convention='board u right, minus board v; +z above board')
 print('CAMERA',rec['view'],'center',rec['camera_center'],'forward',rec['forward_world'])
 im=cv2.imread(str(r/'inputs'/(rec['stem']+'.jpg')))
 hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV)
 components={}
 for name,lo,hi in [('green',(35,100,70),(85,255,255)),('yellow',(18,120,90),(38,255,255)),('red',(0,120,80),(17,255,255))]:
  mask=cv2.inRange(hsv,np.array(lo),np.array(hi));mask[:int(im.shape[0]*.53)]=0
  mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
  contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
  cc=[]
  for c in contours:
   area=cv2.contourArea(c)
   if area<1200:continue
   x,y,w,h=cv2.boundingRect(c)
   if w<20 or h<20:continue
   cc.append(dict(area=float(area),bbox=[x,y,w,h],bbox_norm=[x/5712,y/4284,w/5712,h/4284],contour=cv2.approxPolyDP(c,2.,True).reshape(-1,2).tolist()))
  cc.sort(key=lambda a:-a['area']);components[name]=cc[:12]
  print('COMPONENTS',rec['view'],name,[(round(c['area']),[round(a,3) for a in c['bbox_norm']]) for c in cc[:8]])
 rec['color_components']=components
 (r/'outputs'/('camera_'+rec['view']+'.json')).write_text(json.dumps(rec,indent=2))
(r/'outputs'/'board_geometry.json').write_text(json.dumps(dict(model='provisional_shared_focal_centered_pinhole_zero_distortion',rms_px=rms,K=K.tolist(),board=dict(type='charuco',squares=[14,9],square_size_m=.02,marker_size_m=.015,dictionary='DICT_5X5_1000'),user_supplied_pattern=dict(type='aprilgrid',rows=8,cols=11,spacing=.3),pattern_mismatch=True,cameras=records),indent=2))
print('GEOMETRY_DONE')
