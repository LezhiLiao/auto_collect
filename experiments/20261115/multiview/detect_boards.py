from pathlib import Path
import cv2,json,numpy as np
p=Path('/data/user/TwinAligner/project/auto_collect/demo/261115/video_multiview');r=[]
for f in sorted((p/'frames').glob('*.png')):
 im=cv2.imread(str(f));gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY);ok,c=cv2.findChessboardCornersSB(gray,(11,8),flags=cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_EXHAUSTIVE|cv2.CALIB_CB_ACCURACY);row={'file':f.name,'detected':bool(ok)}
 if ok:row['corners_px']=c.reshape(-1,2).tolist()
 r.append(row);print(f.name,ok,flush=True)
(p/'board_detections.json').write_text(json.dumps(r,indent=2))
