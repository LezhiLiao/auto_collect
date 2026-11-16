from pathlib import Path
import sys,json,torch,numpy as np,cv2
from PIL import Image
root=Path('/data/user/TwinAligner');p=root/'project/auto_collect/demo/261115/video_multiview';out=p/'masks';out.mkdir(exist_ok=True)
try:torch.ops.torchvision.nms
except AttributeError:
 lib=torch.library.Library('torchvision','DEF');lib.define('nms(Tensor boxes, Tensor scores, float iou_threshold) -> Tensor')
sys.path.insert(0,str(root/'preprocessing/sam3'));from sam3.model_builder import build_sam3_image_model
from sam3.model.sam3_image_processor import Sam3Processor
model=build_sam3_image_model(checkpoint_path=str(root/'checkpoints/sam3/sam3.pt'),load_from_HF=False,device='cuda');proc=Sam3Processor(model,device='cuda',confidence_threshold=.25);files=sorted((p/'frames').glob('*.png'));chosen=[0,3,6,9,12,15];rows=[]
with torch.inference_mode(),torch.autocast('cuda',dtype=torch.bfloat16):
 for idx in chosen:
  f=files[idx];im=Image.open(f).convert('RGB');state=proc.set_image(im);prompts={'support':'black articulated camera mounting arm','table':'black perforated optical table','cables':'cable','robot':'robotic arm'}
  if idx in [0,6,15]:prompts.update({'red_cube':'red cube','green_cube':'green cube','yellow_cube':'yellow cube','green_plate':'green plate','green_button':'green push button','yellow_button':'yellow push button','metal_hemisphere':'silver ball'})
  for name,prompt in prompts.items():
   proc.reset_all_prompts(state);pred=proc.set_text_prompt(prompt=prompt,state=state);mm=pred['masks'].detach().float().cpu().numpy().squeeze(1)>.5;sc=pred['scores'].detach().float().cpu().numpy();mask=np.any(mm,axis=0) if len(mm) else np.zeros((im.height,im.width),bool)
   cv2.imwrite(str(out/(f.stem+'_'+name+'.png')),mask.astype('uint8')*255);rows.append({'file':f.name,'class':name,'scores':sc.tolist(),'pixels':int(mask.sum())})
  print('SEGMENTED',f.name,flush=True)
(p/'segmentation.json').write_text(json.dumps(rows,indent=2))
