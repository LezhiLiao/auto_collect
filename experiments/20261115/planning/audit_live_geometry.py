import json,sys
from pathlib import Path
import cv2,numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
sys.path.insert(0,'/home/heidashaui/Project/data_collection/auto_recons/261115_photo_scan_plan')
import screen_offcenter as robot
p=Path('/dev/shm/real_preview_20261115_133616_utc');m=json.loads((p/'scan/wrist/meta.json').read_text());row=json.loads((p/'scan/states.jsonl').read_text());d=cv2.imread('/dev/shm/live_wrist_depth.png',-1);im=cv2.imread('/dev/shm/live_wrist.png');di=m['calibration']['depth'];ci=m['calibration']['color'];ex=m['extrinsics']['depth_to_color'];y,x=np.mgrid[:d.shape[0],:d.shape[1]];z=d*m['calibration']['depth_units_m'];valid=(z>.08)&(z<1.2);pc=np.stack([(x-di['ppx'])*z/di['fx'],(y-di['ppy'])*z/di['fy'],z],-1)[valid];pc=pc@np.array(ex['rotation']).reshape(3,3,order='F').T+ex['translation_m'];K=np.array([[ci['fx'],0,ci['ppx']],[0,ci['fy'],ci['ppy']],[0,0,1.]])
import pyrealsense2 as rs
intr=rs.intrinsics()
for key in ['width','height','fx','fy','ppx','ppy','coeffs']:setattr(intr,key,ci[key])
intr.model=rs.distortion.inverse_brown_conrady
cy,cx=np.mgrid[1:720:2,1:1280:2];grid=np.c_[cx.ravel(),cy.ravel()];rays=np.array([rs.rs2_deproject_pixel_to_point(intr,v.tolist(),1.)[:2] for v in grid]);raytree=cKDTree(rays);rayerr,indices=raytree.query(pc[:,:2]/pc[:,2:]);u=grid[indices];inside=(u[:,0]>=0)&(u[:,0]<1280)&(u[:,1]>=0)&(u[:,1]<720);pc=pc[inside];u=u[inside];T=np.array(row['T_base_wrist_camera']);base=pc@T[:3,:3].T+T[:3,3]
mask=np.zeros((720,1280),np.uint8);cv2.fillPoly(mask,[np.array([[765,151],[854,120],[909,149],[919,259],[846,289],[784,232]])],255);sel=mask[u[:,1],u[:,0]]>0;pts=base[sel];med=np.median(pts,axis=0);pts=pts[np.linalg.norm(pts-med,axis=1)<.07]
q=np.array(row['state_after']['q_rad']);actual=robot.pose(row['state_after']['tcp_base_m_rad']);pred=robot.fk(q)@robot.offset;tcppts=(pts-actual[:3,3])@actual[:3,:3];gs=robot.geoms(q);dist={name:float(np.min(cKDTree(pts).query(pp)[0])-r) for _,name,pp,r in gs};old=json.loads(Path('/dev/shm/video_plan/current_scene.json').read_text())['targets']['yellow_cube']
report={'yellow_surface_points':len(pts),'yellow_surface_median_base_m':np.median(pts,axis=0).tolist(),'yellow_surface_p05_base_m':np.percentile(pts,5,axis=0).tolist(),'yellow_surface_p95_base_m':np.percentile(pts,95,axis=0).tolist(),'old_yellow_target':old,'median_change_m':float(np.linalg.norm(np.median(pts,axis=0)-old['visible_surface_target_base_m'])),'yellow_points_tcp_p05_m':np.percentile(tcppts,5,axis=0).tolist(),'yellow_points_tcp_p95_m':np.percentile(tcppts,95,axis=0).tolist(),'nominal_geometry_to_visible_yellow_surface_m':dist,'fk_actual_tcp_position_error_m':float(np.linalg.norm(pred[:3,3]-actual[:3,3])),'fk_actual_tcp_rotation_error_deg':float(np.rad2deg(Rotation.from_matrix(pred[:3,:3].T@actual[:3,:3]).magnitude())),'motion_commands_sent':False,'depth_color_registration':'SDK inverse Brown deprojection rays, nearest 2px color grid; interior ROI avoids boundary ambiguity'}
Path('/dev/shm/video_plan/live_geometry_audit.json').write_text(json.dumps(report,indent=2));np.savez_compressed('/dev/shm/video_plan/live_yellow_surface.npz',xyz_base_m=pts);cv2.polylines(im,[np.array([[765,151],[854,120],[909,149],[919,259],[846,289],[784,232]])],True,(0,0,255),2);cv2.imwrite('/dev/shm/video_plan/live_yellow_review.png',im);print(json.dumps(report,indent=2))
