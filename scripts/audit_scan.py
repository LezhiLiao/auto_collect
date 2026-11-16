"""Offline image/integrity diagnostics; no automatic motion or pass-by-frame-count."""
import argparse,json
from pathlib import Path
import cv2,numpy as np

def audit(root):
 rows=[];problems=[]
 for path in sorted((root/'scan/wrist/color').glob('*.png')):
  rgb=cv2.imread(str(path));dp=root/'scan/wrist/depth'/path.name;depth=cv2.imread(str(dp),cv2.IMREAD_UNCHANGED)
  if rgb is None or depth is None:problems.append(f'unreadable pair {path.name}');continue
  gray=cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY)
  rows.append(dict(frame=path.stem,laplacian_variance=float(cv2.Laplacian(gray,cv2.CV_64F).var()),dark_fraction=float((gray<5).mean()),clipped_fraction=float((rgb.max(2)>=250).mean()),valid_depth_fraction=float((depth>0).mean()),shape=list(rgb.shape)))
 if not rows:problems.append('no readable wrist pairs')
 states=root/'scan/states.jsonl';n=sum(bool(s.strip()) for s in states.read_text().splitlines()) if states.exists() else 0
 if n!=len(rows):problems.append(f'state/image count mismatch: {n}/{len(rows)}')
 report=dict(frames=len(rows),state_rows=n,integrity_problems=problems,per_frame=rows,limitations=['Image statistics are diagnostics, not target-specific quality acceptance','Calibration, reference detection and surface visibility require separate evidence','Simulation data is not hardware exposure timing validation'])
 (root/'audit.json').write_text(json.dumps(report,indent=2));return report
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('session',type=Path);a=p.parse_args();r=audit(a.session);print(json.dumps({k:v for k,v in r.items() if k!='per_frame'},indent=2))
