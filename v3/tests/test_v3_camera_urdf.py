import copy,sys,tempfile,unittest
from pathlib import Path
import numpy as np,cv2
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from autocollect.config import load
from autocollect.camera import evaluate_candidates,validate_locked_settings

class Camera(unittest.TestCase):
    def test_clipped_exposure_rejected_and_settings_locked(self):
        cfg=load(ROOT/'config.example.yaml')['camera']
        with tempfile.TemporaryDirectory() as d:
            a=Path(d)/'white.png';b=Path(d)/'normal.png';cv2.imwrite(str(a),np.full((100,100,3),255,np.uint8));im=np.indices((100,100)).sum(0)%2*120+40;cv2.imwrite(str(b),np.repeat(im.astype(np.uint8)[:,:,None],3,2))
            report=evaluate_candidates([{'color_path':str(a),'exposure_us':33000},{'color_path':str(b),'exposure_us':10000}],cfg);self.assertEqual(report['selected_exposure_us'],10000)
        readback={k:cfg[k] for k in ['exposure_us','gain','white_balance_k','auto_exposure','auto_white_balance']};self.assertTrue(validate_locked_settings(readback,cfg));readback['auto_exposure']=True
        with self.assertRaises(ValueError):validate_locked_settings(readback,cfg)

class Cad(unittest.TestCase):
    def test_urdf_fk_and_separate_gripper_geometry(self):
        try:import mujoco,trimesh
        except ImportError:self.skipTest('Install requirements-urdf.txt for CAD integration')
        from autocollect.urdf_adapter import UrdfAdapter
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'arm.urdf';links='<link name="base"/>'+''.join(f'<link name="l{i}"><collision><geometry><box size="0.02 0.02 0.02"/></geometry></collision></link>' for i in range(1,7));joints=''.join(f'<joint name="j{i}" type="revolute"><parent link="{("base" if i==1 else "l"+str(i-1))}"/><child link="l{i}"/><origin xyz="0.1 0 0.1"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="10" velocity="1"/></joint>' for i in range(1,7));p.write_text('<robot name="fixture">'+links+joints+'</robot>')
            cfg=load(ROOT/'config.example.yaml');cfg['robot'].update(urdf_dir=d,urdf_file='arm.urdf',flange_link='l6',active_joints=[f'j{i}' for i in range(1,7)],initial_q=[0.]*6,T_flange_camera=np.eye(4).tolist(),gripper_links=['l6'])
            a=UrdfAdapter(cfg);np.testing.assert_allclose(a.fk(np.zeros(6))[:3,3],[.6,0,.6],atol=1e-8);self.assertAlmostEqual(a.gripper_min_z_at_camera(a.fk(np.zeros(6))),.59);self.assertFalse(a.geometry_verified);self.assertEqual(len(a.components),6)
            self.assertEqual(len(a.preview(np.zeros(6))['collision_boxes']),6)
            from autocollect.planner import adapter_for
            cfg['mode']='real';cfg['robot']['adapter']=str(ROOT/'autocollect/urdf_adapter.py')+':create';cfg['robot']['model_evidence']={'controller_fk_verified':True,'gripper_verified':True,'camera_mount_verified':True}
            with self.assertRaisesRegex(ValueError,'controller_joint_limits'):adapter_for(cfg)
            cfg['robot']['controller_joint_limits']={'lower_rad':[-2.]*6,'upper_rad':[2.]*6,'source':'fixture controller spec'};cfg['robot']['model_evidence']['controller_joint_limits_verified']=True
            verified=adapter_for(cfg);self.assertTrue(verified.geometry_verified);np.testing.assert_allclose(verified.lower,[-1.98]*6)
