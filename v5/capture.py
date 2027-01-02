"""Transactional storage for a stationary stop returned by a device adapter."""
import json
from pathlib import Path
import numpy as np
import cv2
from concurrent.futures import ThreadPoolExecutor
from reconstruction.register_fixed import rigid

def commit(base, phase, index, snap, handeye, heldout):
    if phase not in ('objects','background','supplement') or type(index)!=int or index<0:
        raise ValueError('invalid stop')
    if snap.get('stationary') is not True or snap.get('paired') is not True:
        raise ValueError('need synchronized stationary evidence')
    if phase=='supplement' and (index>=12 or heldout):
        raise ValueError('supplement is bounded and train-only')
    transform=rigid(snap['T_base_ee']) @ rigid(handeye)
    extra=phase=='supplement'
    record=dict(id=index,phase='objects' if extra else phase,arm=snap['arm'],
                role='heldout' if index in heldout else 'train',supplement=extra,
                T_base_ee=snap['T_base_ee'],q=snap['q'],unix=snap['unix'])
    frames={}
    for cam in ('wrist','fixed'):
        rgb,z,meta=snap[cam]
        if (rgb.dtype!=np.uint8 or z.dtype!=np.uint16 or z.ndim!=2 or
            rgb.shape!=z.shape+(3,) or not meta['depth_aligned_to_color']
            or not meta['serial'] or not 0<meta['units']<.01):
            raise ValueError('invalid aligned RGB-D')
        frames[cam+'.png']=rgb
        frames[cam+'_z.png']=z
        record[cam]=dict(meta,color=cam+'.png',depth=cam+'_z.png')
    if record['fixed'].get('T_base_camera') is not None:
        raise ValueError('register overview separately')
    record['wrist']['T_base_camera']=transform.tolist()
    data=json.dumps(record,allow_nan=False)
    dst=Path(base)/phase/f'{index:03d}'
    dst.mkdir(exist_ok=False,parents=True)
    def store(k):
        if not cv2.imwrite(str(dst/k),frames[k],[cv2.IMWRITE_PNG_COMPRESSION,2]):
            raise IOError(k)
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(store,frames))
    tmp=dst/'pending.json'
    tmp.write_text(data)
    tmp.replace(dst/'sample.json')
    return record
