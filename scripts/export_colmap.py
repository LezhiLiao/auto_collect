"""Export synthetic wrist frames to a metric COLMAP camera model, using actual poses.
No SfM, training or surface-completeness claim. Leaves the original session untouched.
"""
import argparse,json,shutil
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=False);model=a.output/'sparse/0';model.mkdir(parents=True);images=a.output/'images';images.mkdir();depths=a.output/'depth';depths.mkdir()
scan=a.session/'scan';meta=json.loads((scan/'wrist/meta.json').read_text());k=meta['streams']['color']['intrinsics'];states=[json.loads(s) for s in (scan/'states.jsonl').read_text().splitlines()]
if not states:raise ValueError('Empty capture')
(model/'cameras.txt').write_text(f"1 PINHOLE {k['width']} {k['height']} {k['fx']} {k['fy']} {k['ppx']} {k['ppy']}\n")
lines=[];frames=[]
for i,s in enumerate(states,1):
 name=f"{s['stop']:06d}.png";tcw=np.linalg.inv(s['T_base_camera']);q=Rotation.from_matrix(tcw[:3,:3]).as_quat()[[3,0,1,2]];t=tcw[:3,3]
 lines.extend([f"{i} "+' '.join(map(str,[*q,*t]))+f" 1 {name}", ''])
 for src,dst in [(scan/'wrist/color'/name,images/name),(scan/'wrist/depth'/name,depths/name)]:dst.symlink_to(src.resolve())
 frames.append({'image':f'images/{name}','depth':f'depth/{name}','T_base_camera':s['T_base_camera']})
(model/'images.txt').write_text('\n'.join(lines)+'\n');(model/'points3D.txt').write_text('# No sparse points yet; initialize from aligned depth or triangulate.\n')
(a.output/'dataset.json').write_text(json.dumps({'synthetic':True,'camera_model':k,'depth_units_m':meta['streams']['depth']['units_m'],'camera_axes':'OpenCV','world_frame':'robot_base','source_session':str(a.session.resolve()),'frames':frames,'limitations':['Camera model export only; no sparse points or reconstruction training','Legacy build_base_scene.py hardcodes a different hand-eye; do not use those constants for this dataset']},indent=2))
print('Exported',len(frames),'metric camera poses')
