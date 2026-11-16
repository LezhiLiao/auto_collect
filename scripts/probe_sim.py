from pathlib import Path
import sys,json
p=Path(__file__).resolve().parents[1];sys.path.insert(0,str(p/'env'))
from place_cube.config import load_config
from place_cube.environment import IsaacPlaceCubeEnvironment
from sim_adapter import install
install(IsaacPlaceCubeEnvironment)
c=load_config(p/'configs/simulation.yaml');env=IsaacPlaceCubeEnvironment(c)
try:
 o,m=env.reset(1)
 from PIL import Image
 for n,im in o.images.items():Image.fromarray(im).save(p/'outputs/probe'/f'{n}.png')
 (p/'outputs/probe/state.json').write_text(json.dumps({'joints':o.joint_position.tolist(),'wrist':o.wrist3_pose_base.position.tolist(),'quaternion':o.wrist3_pose_base.quaternion_wxyz.tolist(),'cube':o.cube_center_base.tolist(),'button':o.plate_center_base.tolist()},indent=2))
 print('PROBE_OK',flush=True)
except Exception:
 import traceback;traceback.print_exc();sys.stdout.flush();sys.stderr.flush()
 raise
finally:env.close()
