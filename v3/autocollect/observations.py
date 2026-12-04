"""Small deterministic candidate sets, driven by targets and calibrated usable pixels."""
import math
import numpy as np
from .config import allocate

def look_at(position, target):
    z = np.asarray(target)-position; z /= np.linalg.norm(z)
    x = np.cross(z, [0., 0., 1.])
    if np.linalg.norm(x) < .01: x = np.array([1.,0.,0.])
    x /= np.linalg.norm(x); y = np.cross(z, x)
    T = np.eye(4); T[:3,:3] = np.column_stack([x,y,z]); T[:3,3] = position
    return T

def visible(T, target, usable):
    """Check all projected proxy corners against calibrated allowed/excluded pixels."""
    c = np.array(target['center_m']); s = np.array(target['size_m'])/2
    corners = np.array([c+[x,y,z] for x in [-s[0],s[0]] for y in [-s[1],s[1]] for z in [-s[2],s[2]]])
    pc = (corners-T[:3,3])@T[:3,:3]
    if np.any(pc[:,2] <= .03): return False
    intr = usable['intrinsics']; uv = pc[:,:2]/pc[:,2,None]*[intr['fx'],intr['fy']]+[intr['ppx'],intr['ppy']]
    x0,y0,x1,y1 = usable['allowed_rect_xyxy']; margin = usable.get('margin_px', 8)
    if np.any(uv < [x0+margin,y0+margin]) or np.any(uv > [x1-margin,y1-margin]): return False
    # Rasterize the projected hull, so a finger polygon cannot hide between tested corners.
    import cv2
    region = np.zeros((intr['height'],intr['width']),np.uint8)
    cv2.fillConvexPoly(region, cv2.convexHull(np.rint(uv).astype(np.int32)), 1)
    for polygon in usable.get('exclusion_polygons_px', []):
        mask=np.zeros_like(region);cv2.fillPoly(mask,[np.array(polygon,dtype=np.int32)],1)
        if np.any(region & mask): return False
    return True

def generate(cfg, scene, usable, adapter, phase):
    p=cfg['planning']; rows=[]
    if phase=='objects':
        targets=scene['objects']; counts=allocate(p['objects']['count'],[1]*len(targets))
        for target, count in zip(targets,counts):
            layers=allocate(count,p['objects']['layer_weights'])
            for layer,(gap,n) in enumerate(zip(p['objects']['layers_m'],layers)):
                for k in range(n):
                    az=math.radians(-150+p['objects']['azimuth_span_deg']*(k+.5)/max(n,1))
                    rows.append({'target':target,'group':'objects','view_type':f'layer_{layer}', 'layer_m':gap,'azimuth_rad':az,'ordinal':k,'ordinal_count':n})
    else:
        bg=p['background']; quotas=allocate(bg['count'],[bg['operation_ratio'],bg['context_ratio']])
        for group,n in zip(['operation','context'],quotas):
            regions=scene[group+'_regions']
            if not regions: raise ValueError(f'{group} background regions are missing; agent must infer them from global views')
            region_counts=allocate(n,[1]*len(regions))
            if min(region_counts)<bg['min_known_region_views']:raise ValueError('Background budget cannot cover every declared region')
            for region,nr in zip(regions,region_counts):
                kinds=list(bg['view_types']); counts=allocate(nr,list(bg['view_types'].values()))
                for kind,nk in zip(kinds,counts):
                    for k in range(nk):
                        # Fixed directions for walls; small projected patches for broad surfaces.
                        target=dict(region); target['size_m']=list(region['size_m']) if kind=='high_global' else [min(float(x),.035) for x in region['size_m']]
                        u=(k+.5)/max(nk,1); target['center_m']=list(region['center_m'])
                        for j in ([] if kind=='high_global' else [0,1]): target['center_m'][j]+=(region['size_m'][j]*.65)*(u-.5)*(-1 if j else 1)
                        rows.append({'target':target,'region':region,'group':group,'view_type':kind,'azimuth_rad':2*math.pi*u,'ordinal':k,'ordinal_count':nk,'direction_only':not region.get('known_geometry',True)})
    for row in rows:
        target=row['target']; c=np.array(target['center_m']); size=np.array(target['size_m']); az=row['azimuth_rad']
        candidates=[]
        for flex in [0., p['lateral_flexibility_m'], -p['lateral_flexibility_m']]:
            if phase=='objects':
                top=c[2]+size[2]/2; gap=row['layer_m']; radius=max(.16,float(max(size[:2]))*2)+flex
                pos=c+np.array([radius*math.cos(az),radius*math.sin(az),.20])
                # Solve the CAD gripper clearance, NOT camera height, with a bounded iteration.
                for _ in range(12):
                    T=look_at(pos,c); minz=adapter.gripper_min_z_at_camera(T)
                    dz=top+gap-minz;pos[2]+=dz
                    if abs(dz)<.0002:break
                T=look_at(pos,c)
                gap_error=abs(adapter.gripper_min_z_at_camera(T)-top-gap)
                if gap_error>p['height_tolerance_m']:continue
            else:
                kind=row['view_type']; bg=p['background']; height=bg['height_m'][kind]; tilt=math.radians(bg['tilt_from_vertical_deg'][kind]);radius=height*math.tan(tilt)+flex
                normal=row['region'].get('normal')
                if normal is not None:
                    normal=np.array(normal,dtype=float);normal/=np.linalg.norm(normal)
                    tangent=np.cross(normal,[0.,0.,1.])
                    pos=c+normal*max(.22,height)+tangent*(.12*math.sin(az));pos[2]+=.04*math.cos(az)
                else:pos=c+np.array([radius*math.cos(az),radius*math.sin(az),height])
                T=look_at(pos,c)
            if visible(T,target,usable):candidates.append(T.tolist())
        row['camera_candidates']=candidates
    return rows
