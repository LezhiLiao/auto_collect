from pathlib import Path
import cv2,numpy as np,json,yaml
ROOT=Path(__file__).resolve().parents[1];out=ROOT/'scene';cv2.setNumThreads(4)
config=yaml.safe_load((ROOT/'config.yaml').read_text());d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
board=cv2.aruco.CharucoBoard((14,9),.02,.015,d);obj=board.getObjPoints();objects=[];pixels=[];records=[]
for key,stem in [('x','para_y_look_to_x+'),('y','parax_look_to_y+')]:
 det=json.loads((out/(stem+'_markers.json')).read_text());op=np.concatenate([obj[i] for i in det['ids']]).astype(np.float32);ip=np.asarray(det['corners'],np.float32).reshape(-1,2)
 H,mask=cv2.findHomography(op[:,:2],ip,cv2.RANSAC,4);keep=mask.ravel().astype(bool);objects.append(op[keep]);pixels.append(ip[keep])
 records.append({'view':key,'stem':stem,'homography_raw_board_to_image':H.tolist(),'inliers':int(keep.sum()),'total_corners':len(op),'object_points_raw':op.tolist(),'pixels':ip.tolist()})
K=np.array([[5000.,0,2856.],[0,5000.,2142.],[0,0,1.]])
flags=cv2.CALIB_USE_INTRINSIC_GUESS|cv2.CALIB_FIX_PRINCIPAL_POINT|cv2.CALIB_FIX_ASPECT_RATIO|cv2.CALIB_ZERO_TANGENT_DIST
for n in ['CALIB_FIX_K1','CALIB_FIX_K2','CALIB_FIX_K3','CALIB_FIX_K4','CALIB_FIX_K5','CALIB_FIX_K6']:flags|=getattr(cv2,n)
rms,K,dist,rvecs,tvecs=cv2.calibrateCamera(objects,pixels,(5712,4284),K,np.zeros(5),flags=flags)
for rec,rv,tv in zip(records,rvecs,tvecs):
 R=cv2.Rodrigues(rv)[0]@np.diag([1.,-1.,-1.]);t=tv.ravel()
 rec.update(K=K.tolist(),R_world_to_camera=R.tolist(),t_world_to_camera=t.tolist(),camera_center=(-R.T@t).tolist(),forward_world=(R.T[:,2]).tolist(),world_convention='board x right, -board y; +z above board')
 im=cv2.imread(str(ROOT/(rec['stem']+'.jpg')));hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV);components={}
 for name,lo,hi in [('green',(35,100,70),(85,255,255)),('yellow',(18,120,90),(38,255,255)),('red',(0,120,80),(17,255,255))]:
  mask=cv2.inRange(hsv,np.array(lo),np.array(hi));mask[:int(im.shape[0]*.50)]=0;mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8));contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE);cc=[]
  for co in contours:
   area=cv2.contourArea(co);x,y,w,h=cv2.boundingRect(co)
   if area<1500 or w<20 or h<20:continue
   cc.append({'area':float(area),'bbox':[x,y,w,h],'bbox_norm':[x/5712,y/4284,w/5712,h/4284]})
  cc.sort(key=lambda x:-x['area']);components[name]=cc[:12]
  print('COMPONENTS',rec['view'],name,[(round(x['area']),[round(a,3) for a in x['bbox_norm']]) for x in cc[:8]])
 rec['color_components']=components
 (out/('camera_'+rec['view']+'.json')).write_text(json.dumps(rec,indent=2)+'\n')
(out/'board_geometry.json').write_text(json.dumps({'rms_px':rms,'K':K.tolist(),'board':{'type':'charuco','squares_cols_rows':[14,9],'square_size_m':.02,'marker_size_m':.015,'dictionary':'DICT_5X5_1000'},'assumptions':'shared focal length, centered principal point, zero distortion; provisional global-image model, not independent camera calibration','cameras':records},indent=2)+'\n')
print('GLOBAL_BOARD_GEOMETRY',rms,K.tolist())
