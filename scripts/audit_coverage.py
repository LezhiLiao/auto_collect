"""Measured camera directions and target-center depth evidence, not full surface coverage."""
import argparse,json
from pathlib import Path
import numpy as np
from PIL import Image
p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--profile',type=Path,required=True);a=p.parse_args();profile=json.loads(a.profile.read_text());report={}
for phase in ['objects','background']:
 scan=a.run/phase/'scan';states=[json.loads(s) for s in (scan/'states.jsonl').read_text().splitlines()];meta=json.loads((scan/'wrist/meta.json').read_text());k=meta['streams']['color']['intrinsics'];targets=[]
 for target in profile['targets']:
  if target['phase']!=phase:continue
  center=np.array(target['center_base_m']);observations=[]
  for s in states:
   t=np.array(s['T_base_camera']);local=(np.linalg.inv(t)@np.r_[center,1])[:3]
   if local[2]<=0:continue
   uv=np.array([k['fx']*local[0]/local[2]+k['ppx'],k['fy']*local[1]/local[2]+k['ppy']]);u,v=np.round(uv).astype(int)
   if not (0<=u<k['width'] and 0<=v<k['height']):continue
   depth=np.asarray(Image.open(scan/'wrist/depth'/f"{s['stop']:06d}.png"))*meta['streams']['depth']['units_m'];z=depth[v,u]
   delta=t[:3,3]-center;az=float(np.rad2deg(np.arctan2(delta[1],delta[0]))%360);el=float(np.rad2deg(np.arctan2(delta[2],np.linalg.norm(delta[:2]))))
   observations.append({'frame':s['stop'],'azimuth_deg':az,'elevation_deg':el,'center_pixel':uv.tolist(),'center_depth_m':float(z),'center_depth_consistent':bool(z>0 and abs(z-local[2])<.06)})
  consistent=[o for o in observations if o['center_depth_consistent']]
  targets.append({'target':target['name'],'center_in_frame_count':len(observations),'depth_consistent_count':len(consistent),'azimuth_bins_30deg':sorted(set(int(o['azimuth_deg']//30) for o in consistent)),'observations':observations})
 report[phase]=targets
report['limitations']=['Target-center test is only a visibility proxy, not a segmented visible-area or surface coverage test','Depth of Gaussian assets may be incomplete; report this separately','No automatic rescan']
(a.run/'coverage_report.json').write_text(json.dumps(report,indent=2))
