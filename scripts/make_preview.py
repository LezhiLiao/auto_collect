from pathlib import Path
import argparse,json
import numpy as np
from PIL import Image,ImageDraw
p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args()
frames=[]
for phase in ['objects','background']:
 paths=sorted((a.run/phase/'scan/wrist/color').glob('*.png'))
 for path in [paths[i] for i in np.linspace(0,len(paths)-1,min(8,len(paths)),dtype=int)]:
  im=Image.open(path).convert('RGB').resize((320,180));tile=Image.new('RGB',(320,205));tile.paste(im,(0,25));ImageDraw.Draw(tile).text((8,6),phase+' / '+path.stem,fill='white');frames.append(tile)
if not frames:raise RuntimeError('No captured frames')
canvas=Image.new('RGB',(320*4,205*((len(frames)+3)//4)))
for i,im in enumerate(frames):canvas.paste(im,((i%4)*320,(i//4)*205))
canvas.save(a.run/'preview.jpg')
