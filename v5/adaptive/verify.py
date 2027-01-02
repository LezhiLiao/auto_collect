"""Read-only, pre-clearance wrist coverage check. See COVERAGE.md."""
import argparse
import json
import math
from functools import lru_cache
from pathlib import Path

import cv2 as cv
import numpy as np

ROOT = Path(__file__).resolve().parent
GEOMETRY = ROOT.parent / 'regions/geometry.json'
OUT = ROOT / 'out/coverage.json'
RULES = dict(min_views=6, min_close_views=2, close_m=.4, close_min_area=2500,
             min_azimuth_sectors=4, max_azimuth_gap_deg=180, min_elevation_span_deg=15,
             min_projected_in_frame=.80, min_color_px=500, min_color_support=.10,
             min_3d_px=250, min_depth_fraction=.35, ignore_az_above_deg=75)
# Broad OpenCV hue intervals. Only a weak image cue; IDs also require spatial association.
HUES = dict(red=[(0,12),(166,179)], orange=[(3,29)], yellow=[(16,41)], green=[(33,95)])


def read(path):
    return json.loads(Path(path).read_text())


def models(geometry):
    data = read(geometry)
    floor = data['work_surface']['approx_z_m']
    priors = Path(geometry).with_name(Path(geometry).name.replace('_geometry.json','_observations.json'))
    widths = read(priors).get('object_extent_prior_xy_m',{}) if priors.is_file() else {}
    result = {}
    for name,item in data['objects'].items():
        c = np.array(item['estimated_center_m'],float)
        width = item.get('width_m',widths.get(name))
        if width is None:
            lo,hi = item['coarse_keepout_m']
            width = hi[0]-lo[0]-.06  # geometry.py adds .03 m per side
        height = item.get('height_m',2*(c[2]-floor))
        if min(width,height)<=0:
            raise ValueError(f'{name}: positive physical dimensions required')
        hue = name.split('_')[0]
        bands = item.get('hue_ranges', HUES.get(hue))
        if not bands or not all(0<=a<=b<=179 for a,b in bands):
            raise ValueError(f'{name}: please provide a compatible appearance model')
        if item.get('shape', 'box' if name.endswith('cube') else 'disc') == 'box':
            xy = np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*width/2
        else:
            a = np.arange(32)*math.pi/16
            xy = np.column_stack((np.cos(a),np.sin(a)))*width/2
        vertices = np.array([[x,y,z] for x,y in xy for z in [-height/2,height/2]])+c
        result[name] = (c, vertices, width, height, bands)
    return result


@lru_cache(maxsize=3)
def rays(shape,params):
    h,w = shape
    fx,fy,cx,cy,*dist = params
    K = np.array([[fx,0,cx],[0,fy,cy],[0,0,1]],float)
    D = np.array(dist,float)
    uv = np.indices((h,w),dtype=np.float32)[::-1].transpose(1,2,0).copy()
    xy = cv.undistortPoints(uv.reshape(-1,1,2),K,D).reshape(-1,2)
    return K,D,np.column_stack([xy,np.ones(h*w,np.float32)]).reshape(h,w,3)


def measure(model,hsv,z,T,K,D,ray,probe=None):
    c,V,width,height,hues = model
    R,C = T[:3,:3],T[:3,3]
    rel = C-c
    dist = float(np.linalg.norm(rel))
    result = dict(distance_m=round(dist,4),
                  azimuth_deg=round(math.degrees(math.atan2(rel[1],rel[0])),2),
                  elevation_deg=round(math.degrees(math.atan2(rel[2],np.linalg.norm(rel[:2]))),2),
                  in_frame=0.,expected_px=0,color_px=0,raw_depth_px=0,effective_px=0,
                  valid_fraction=0.,occluded_fraction=0.,seen=False,usable=False,close=False)
    Vcam = (V-C)@R
    if Vcam[:,2].min()<=.01:
        return result
    p = cv.projectPoints(Vcam,np.zeros(3),np.zeros(3),K,D)[0]
    hull = cv.convexHull(np.rint(p).astype(np.int32))
    area = float(cv.contourArea(hull))
    result['expected_px'] = round(area)
    x,y,w,h = cv.boundingRect(hull)
    x1,y1 = min(z.shape[1],x+w),min(z.shape[0],y+h)
    x,y = max(0,x),max(0,y)
    if x>=x1 or y>=y1 or area<1:
        return result
    mask = np.zeros((y1-y,x1-x),np.uint8)
    cv.fillConvexPoly(mask,hull-[x,y],1)
    inside = mask.astype(bool)
    fraction = min(1.,float(inside.sum()/area))
    result['in_frame'] = round(fraction,4)
    depth = z[y:y1,x:x1]
    nearer = (depth>0)&(depth<Vcam[:,2].min()-.025)&inside
    result['occluded_fraction'] = round(float(nearer.sum()/max(1,inside.sum())),4)
    H,S,V = hsv[y:y1,x:x1].transpose(2,0,1)
    ok = np.zeros_like(inside)
    for a,b in hues:
        ok |= (H>=a)&(H<=b)
    # Include invalid-depth colour pixels when measuring range sensor dropout.
    color = inside & ok & (S>=45) & (V>=35)
    n = int(color.sum())
    result['color_px'] = n
    result['seen'] = n>=RULES['min_color_px'] and n/area>=RULES['min_color_support']
    good = color & (depth>0)
    result['raw_depth_px'] = int(good.sum())
    if n:
        pts = ray[y:y1,x:x1][good]*depth[good,None]
        local = pts@R.T + rel
        keep = (np.abs(local[:,2]) <= height/2+.018) & (np.abs(local[:,:2]).max(axis=1)<=width/2+.020)
        m = int(keep.sum())
        if probe is not None:
            yy,xx = np.nonzero(good)
            yy,xx = yy[keep]+y,xx[keep]+x
            tile = z[max(0,y-1):y1+1,max(0,x-1):x1+1].copy()
            tile[(tile<=.12)|(tile>=2.3)] = 0
            spread = cv.dilate(tile,None)-cv.erode(tile,None)
            y0,x0 = yy-max(0,y-1),xx-max(0,x-1)
            stable = (tile[y0,x0]>0) & (spread[y0,x0]<.025)
            probe['stable_depth_px'] = int(stable.sum())
            probe['stable_stride3_px'] = int((stable & (yy%3==0)&(xx%3==0)).sum())
        result['effective_px'] = m
        result['valid_fraction'] = round(m/n,4)
        result['usable'] = (result['seen'] and fraction>=RULES['min_projected_in_frame']
                            and m>=RULES['min_3d_px'] and m/n>=RULES['min_depth_fraction'])
        result['close'] = result['usable'] and dist<=RULES['close_m'] and area>=RULES['close_min_area']
    return result


def wrap(angle):
    return round((angle+180)%360-180,2)


def gaps(angles):
    if not angles:
        return [(360.,0.)]
    a = sorted(angles)
    return sorted([(round(y-x,2),wrap((x+y)/2)) for x,y in zip(a,a[1:]+[a[0]+360])],reverse=True)


def summarize(name,rows):
    usable = [r for r in rows if r['usable']]
    close = [r for r in usable if r['close']]
    angles = [r['azimuth_deg'] for r in usable if r['elevation_deg']<=RULES['ignore_az_above_deg']]
    elevations = [r['elevation_deg'] for r in usable]
    elevation_span = round(max(elevations)-min(elevations),2) if usable else 0.
    sectors = sorted({int((a%360)//45) for a in angles})
    largest = gaps(angles)[0]
    reasons = []
    if len(usable)<RULES['min_views']:
        reasons.append('insufficient_effective_rgbd')
    if len(close)<RULES['min_close_views']:
        reasons.append('missing_closeup')
    if len(sectors)<RULES['min_azimuth_sectors'] or largest[0]>RULES['max_azimuth_gap_deg']:
        reasons.append('azimuth_gap')
    if elevation_span<RULES['min_elevation_span_deg']:
        reasons.append('elevation_gap')
    requests = []
    proposals = list(angles)
    # One short batch. The planner may discard infeasible suggestions.
    count = min(4,max(1, RULES['min_views']-len(usable), RULES['min_close_views']-len(close),
                      RULES['min_azimuth_sectors']-len(sectors), math.ceil(largest[0]/180)-1))
    for i in range(count if reasons else 0):
        _,az = gaps(proposals)[0]
        proposals.append(az)
        e = 65 if elevations and np.median(elevations)<55 else 42
        if i%2:
            e = 107-e
        requests.append(dict(target=name,azimuth_deg=az,elevation_deg=e,distance_m=.36,
                             priority=1 if len(usable)<RULES['min_views'] else 2,
                             reason=','.join(reasons)))
    def stats(field):
        vals = [r[field] for r in usable]
        return dict(min=min(vals),median=float(np.median(vals)),max=max(vals)) if vals else None
    return dict(passed=not reasons, reasons=reasons, usable_views=len(usable),
                seen_color_views=sum(bool(r['seen']) for r in rows),close_views=len(close),
                projected_views=sum(r['in_frame']>=RULES['min_projected_in_frame'] for r in rows),
                clipped_views=sum(0<r['in_frame']<RULES['min_projected_in_frame'] for r in rows),
                color_px=stats('color_px'),effective_px=stats('effective_px'),depth_fraction=stats('valid_fraction'),
                usable_distance_m=stats('distance_m'),azimuth_sectors_45deg=sectors,
                largest_gap_deg=largest[0],gap_midpoint_deg=largest[1],
                elevation_deg=stats('elevation_deg'),elevation_span_deg=elevation_span,
                usable_frames=[r['source'] for r in usable],rows=rows),requests


def verify(directories,geometry_path=GEOMETRY,diagnostics=None):
    if isinstance(directories,(str,Path)):
        directories=[directories]
    targets = models(geometry_path)
    if not targets:
        raise ValueError('empty target set')
    samples = {name:[] for name in targets}
    seen = set()
    excluded = duplicates = 0
    for directory in directories:
        directory = Path(directory)
        if not directory.is_dir():
            raise FileNotFoundError(directory)
        session = directory/'session.json'
        heldout = set(map(int,read(session).get('heldout',[]))) if session.exists() else set()
        for path in sorted(directory.glob('*/sample.json')):
            if path.parent.name.isdigit() and int(path.parent.name) in heldout:
                excluded+=1
                continue
            row = read(path)
            if row.get('role')!='train' or row.get('phase')!='objects' or int(row['id']) in heldout:
                excluded+=1
                continue
            wrist = row['wrist']
            key = (wrist['serial'], wrist['frame'], wrist['time_ms'])
            if key in seen:
                duplicates+=1
                continue
            seen.add(key)
            img = cv.imread(str(path.parent/wrist['color']),cv.IMREAD_COLOR)
            dep = cv.imread(str(path.parent/wrist['depth']),cv.IMREAD_UNCHANGED)
            if img is None or dep is None or dep.shape!=img.shape[:2] or dep.dtype!=np.uint16:
                raise ValueError(f'invalid RGB-D pair {path}')
            T = np.array(wrist['T_base_camera'],float)
            if T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=.001):
                raise ValueError(f'invalid pose {path}')
            K,D,ray = rays(dep.shape,tuple(wrist[k] for k in ['fx','fy','cx','cy'])+tuple(wrist['dist']))
            hsv = cv.cvtColor(img,cv.COLOR_BGR2HSV)
            z = dep.astype(np.float32)*wrist['units']
            for name,model in targets.items():
                probe = {} if diagnostics is not None else None
                m = measure(model,hsv,z,T,K,D,ray,probe)
                if diagnostics is not None:
                    info = diagnostics.setdefault(name,dict(color_px=0,raw_depth_px=0,effective_px=0,
                        stable_depth_px=0,stable_stride3_px=0,foreground_obstruction_gt10pct=0))
                    for key in ['color_px','raw_depth_px','effective_px','stable_depth_px','stable_stride3_px']:
                        info[key] += m.get(key,probe.get(key,0))
                    info['foreground_obstruction_gt10pct'] += int(m['occluded_fraction']>.10)
                samples[name].append(dict(source=str(path.parent),**m))
    objects,requests = {},[]
    for name,rows in samples.items():
        objects[name],extra = summarize(name,rows)
        requests.extend(extra)
    requests.sort(key=lambda r:r['priority'])
    return dict(passed=not requests,objects=objects,requests=requests,training_views=len(seen),
                excluded=excluded,duplicates=duplicates,rules=RULES,
                scope='Train wrist RGB-D only. Color and geometry support proxies. No reconstruction or safety verdict.')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('directories',type=Path,nargs='+')
    parser.add_argument('--geometry',type=Path,default=GEOMETRY)
    parser.add_argument('--out',type=Path,default=OUT)
    parser.add_argument('--diagnostics',type=Path)
    args=parser.parse_args()
    diagnostic = {} if args.diagnostics else None
    report=verify(args.directories,args.geometry,diagnostic)
    if args.diagnostics:
        args.diagnostics.parent.mkdir(exist_ok=True,parents=True)
        info=dict(objects=diagnostic,training_views=report['training_views'],
                  scope="Raw wrist grids only. Approximate local depth and stride filters. No rectification, robot mask, fusion, optimization or heldout data.")
        args.diagnostics.write_text(json.dumps(info,allow_nan=False,indent=1)+'\n')
    args.out.parent.mkdir(exist_ok=True,parents=True)
    args.out.write_text(json.dumps(report,allow_nan=False,indent=1)+'\n')
    print(report['training_views'],'training frames',len(report['requests']),'suggestions')
    for name,obj in report['objects'].items():
        print(name,{k:v for k,v in obj.items() if k not in ['rows','usable_frames']})
