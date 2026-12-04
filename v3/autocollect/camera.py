"""Offline preflight scoring for real, adapter-captured exposure candidates."""
from pathlib import Path
import numpy as np
import cv2

def evaluate_candidates(samples, camera_config):
    results=[]
    for sample in samples:
        image=cv2.imread(str(Path(sample['color_path'])))
        if image is None:raise ValueError('Candidate image could not be decoded')
        h,w=image.shape[:2];roi=image[h//8:7*h//8,w//8:7*w//8];gray=cv2.cvtColor(roi,cv2.COLOR_BGR2GRAY)
        white=float(np.mean(np.all(roi>=250,axis=2)));channel=float(np.mean(np.any(roi>=250,axis=2)));brightness=float(np.mean(gray));sharp=float(cv2.Laplacian(gray,cv2.CV_64F).var())
        passed=white<=camera_config['max_white_clip_fraction'] and channel<=camera_config['max_channel_clip_fraction'] and brightness>=20
        results.append(dict(sample,white_clip_fraction=white,channel_clip_fraction=channel,mean_luma=brightness,laplacian_variance=sharp,passed=passed))
    good=[r for r in results if r['passed']]
    if not good:raise ValueError('All tested exposure candidates clip or are too dark; adjust lighting/exposure before collection')
    # Shorter exposure wins when sharpness is comparable; do not automatically keep33000us.
    best=max(good,key=lambda r:(round(np.log1p(r['laplacian_variance']),1),-r['exposure_us']))
    return {'status':'passed','selected_exposure_us':best['exposure_us'],'candidates':results,'sharpness_is_not_focus_proof':True}

def validate_locked_settings(readback,cfg):
    expected={'exposure_us':cfg['exposure_us'],'gain':cfg['gain'],'white_balance_k':cfg['white_balance_k'],'auto_exposure':False,'auto_white_balance':False}
    if any(readback.get(k)!=v for k,v in expected.items()):raise ValueError('Camera manual settings/readback mismatch')
    return True
