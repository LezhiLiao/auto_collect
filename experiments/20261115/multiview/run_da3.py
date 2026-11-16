from pathlib import Path
import sys,torch,numpy as np,json,time
root=Path('/data/user/TwinAligner');sys.path.insert(0,str(root/'project/simfoundry/deps/Depth-Anything-3/src'));from depth_anything_3.api import DepthAnything3
p=root/'project/auto_collect/demo/261115/video_multiview';files=sorted((p/'frames').glob('*.png'));print('Loading local DA3 nested model',flush=True);model=DepthAnything3.from_pretrained(str(root/'project/simfoundry/checkpoints/DA3NESTED-GIANT-LARGE-1.1')).to('cuda')
with torch.inference_mode():pred=model.inference([str(f) for f in files],process_res=504)
np.savez_compressed(p/'da3_multiview.npz',depth=pred.depth,conf=pred.conf,extrinsics=pred.extrinsics,intrinsics=pred.intrinsics,images=pred.processed_images);(p/'da3_sources.json').write_text(json.dumps({'frames':[f.name for f in files],'model':'DA3NESTED-GIANT-LARGE-1.1','checkpoint':str(root/'project/simfoundry/checkpoints/DA3NESTED-GIANT-LARGE-1.1'),'extrinsics_convention':'world_to_camera','raw_predictions_not_robot_frame':True},indent=2));print('DA3 COMPLETE',pred.depth.shape,flush=True)
