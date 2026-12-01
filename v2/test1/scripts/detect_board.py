from pathlib import Path
import cv2,json,hashlib
cv2.setNumThreads(4)
r=Path(__file__).resolve().parents[1]
dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
params=cv2.aruco.DetectorParameters()
params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
detector=cv2.aruco.ArucoDetector(dictionary,params)
for p in sorted((r/'inputs').glob('*.jpg')):
 image=cv2.imread(str(p))
 if image is None:raise ValueError(str(p))
 corners,ids,_=detector.detectMarkers(image)
 if ids is None:raise ValueError('No markers: '+str(p))
 record=dict(image=p.name,dictionary='DICT_5X5_1000',shape=[image.shape[1],image.shape[0]],ids=ids.flatten().tolist(),corners=[x.reshape(4,2).tolist() for x in corners],sha256=hashlib.sha256(p.read_bytes()).hexdigest())
 (r/'outputs'/(p.stem+'_markers_full.json')).write_text(json.dumps(record,indent=2))
 print(p.name,len(ids),'markers')
