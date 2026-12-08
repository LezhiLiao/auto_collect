"""Foreground coverage quotas and independent checks on actual accepted poses."""
import math
from collections import Counter
import numpy as np
from .config import allocate


def slots(total, policy):
    names=list(policy['view_types']);quotas=allocate(total,[policy['view_types'][k]['ratio'] for k in names]);used=[0]*len(names)
    if min(quotas)<1:raise ValueError('Object image budget cannot include all three angle classes')
    # Spread each angle class around the full azimuth span, not three contiguous arcs.
    for i in range(total):
        k=max((j for j in range(len(names)) if used[j]<quotas[j]),key=lambda j:(i+1)*quotas[j]/total-used[j])
        used[k]+=1
        yield names[k],i


def pose_angles(T,target,bins):
    offset=np.asarray(T)[:3,3]-np.asarray(target['center_m'])
    tilt=math.degrees(math.atan2(np.linalg.norm(offset[:2]),offset[2]))
    azimuth=math.degrees(math.atan2(offset[1],offset[0]))
    sector=min(bins-1,int(((azimuth+180)%360)/360*bins))
    return tilt,azimuth,sector


def audit(views,scene,policy):
    if policy.get('coverage_policy')!='balanced':return {'policy':'legacy_layers'}
    targets=scene['objects'];counts=allocate(policy['count'],[1]*len(targets));report={}
    for target,n in zip(targets,counts):
        rows=[v for v in views if v['target']['id']==target['id']]
        names=list(policy['view_types']);expected=dict(zip(names,allocate(n,[policy['view_types'][k]['ratio'] for k in names])))
        actual=Counter(v['view_type'] for v in rows);sectors=set()
        if dict(actual)!=expected:raise ValueError(f"Angle quota missing for {target['id']}: {dict(actual)} != {expected}")
        for v in rows:
            tilt,az,sector=pose_angles(v['T_base_camera'],target,policy['azimuth_bins'])
            lo,hi=policy['view_types'][v['view_type']]['tilt_deg']
            if not lo-1e-6<=tilt<=hi+1e-6:raise ValueError('Actual camera tilt outside requested coverage class')
            sectors.add(sector)
        required=min(n,policy['azimuth_bins'])
        if len(sectors)<required:raise ValueError(f"Azimuth coverage incomplete for {target['id']}: {len(sectors)}/{required}")
        report[target['id']]={'images':n,'angle_counts':dict(actual),'azimuth_sectors':sorted(sectors),
                              'surface_scope':'reachable visible surfaces; table-contact underside excluded',
                              'image_visibility_check_required':True}
    return report
