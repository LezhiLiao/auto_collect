import unittest,tempfile,json,sys,subprocess
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from PIL import Image
P=Path(__file__).resolve().parents[1]
class Export(unittest.TestCase):
 def test_export_pose_inverts_camera_to_base(self):
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);scan=root/'session/scan';w=scan/'wrist';(w/'color').mkdir(parents=True);(w/'depth').mkdir()
   Image.new('RGB',(8,6)).save(w/'color/000000.png');Image.fromarray(np.ones((6,8),dtype=np.uint16)).save(w/'depth/000000.png')
   k=dict(width=8,height=6,fx=4,fy=4,ppx=4,ppy=3)
   (w/'meta.json').write_text(json.dumps({'streams':{'color':{'intrinsics':k},'depth':{'units_m':.0001}}}))
   t=np.eye(4);t[:3,:3]=Rotation.from_rotvec([.1,.4,-.3]).as_matrix();t[:3,3]=[.3,-.5,.2]
   (scan/'states.jsonl').write_text(json.dumps({'stop':0,'T_base_camera':t.tolist()})+'\n')
   subprocess.run([sys.executable,str(P/'scripts/export_colmap.py'),str(root/'session'),str(root/'model')],check=True,capture_output=True)
   row=(root/'model/sparse/0/images.txt').read_text().splitlines()[0].split();q=np.array(row[1:5],float);r=Rotation.from_quat(q[[1,2,3,0]]).as_matrix();tr=np.array(row[5:8],float)
   np.testing.assert_allclose(r@t[:3,:3],np.eye(3),atol=1e-10);np.testing.assert_allclose(r@t[:3,3]+tr,0,atol=1e-10)
   self.assertTrue((w/'color/000000.png').is_file())
