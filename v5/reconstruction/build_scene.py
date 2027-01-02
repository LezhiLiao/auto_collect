"""New RGB-D scan to metric, centered PGSR inputs. Never opens held-out images."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from functools import lru_cache

import cv2
import numpy as np
from .register_fixed import View, require, rigid, save, sha, transform, run as register

PGSR = Path(os.environ.get('PGSR_ROOT','external/pgsr')).resolve()
COUNTS = {'objects': 75, 'background': 150}
TEST = {'objects': tuple(range(4, 68, 9)), 'background': tuple(range(4, 145, 10))}
if os.environ.get('AUTOCOLLECT_SPLIT'):
    spec=json.loads(Path(os.environ['AUTOCOLLECT_SPLIT']).read_text())
    for phase in COUNTS:
        n=spec[phase]['count']
        ids=spec[phase]['heldout']
        require(type(n) is int and 13<=n<=999 and ids and len(set(ids))==len(ids)
                and all(type(i) is int and 0<=i<n for i in ids) and n-len(ids)>=12,
                'invalid stop split')
        COUNTS[phase]=n
        TEST[phase]=tuple(sorted(ids))
SIZE = (640, 360)
POLICY = dict(voxel_m=.0035, depth_min_m=.12, depth_max_m=2.3, seed_limit=350000,
              fixed_max_train=1, iterations=18000, densify_until=9000)


def read(p):
    return json.loads(p.read_text())


def record(base, phase, i, cam):
    extra = phase=='objects' and i>=COUNTS[phase]
    local = i-COUNTS[phase] if extra else i
    path = base / ('supplement' if extra else phase) / f'{local:03d}'
    sample = read(path / 'sample.json')
    expected='heldout' if i in TEST[phase] else 'train'
    require(sample.get('role',expected)==expected and sample.get('id',local)==local,'wrong role or stop')
    require(sample.get('phase',phase)==phase, 'unexpected phase or lighting image')
    if extra:
        require(sample.get('role')=='train' and sample.get('id')==local
                and sample.get('supplement') is True, 'invalid supplement')
    elif i not in TEST[phase]:
        require(sample.get('role','train')=='train','not a training sample')
    d = dict(sample[cam])
    for k, filename in [('color', cam+'.png'), ('depth', cam+'_z.png')]:
        require(Path(d[k]).name == filename, 'unexpected capture filename')
        d[k] = str(path / filename)
        require(Path(d[k]).is_file(), 'missing '+filename)
    if cam == 'wrist':
        rigid(d['T_base_camera'])
    else:
        require(d.get('T_base_camera') is None, 'fixed pose must be unknown')
        d.pop('T_base_camera', None)
    d['id'] = f'{i:03d}'
    return d


def load(p, mode=-1):
    a = cv2.imread(str(p), mode)
    require(a is not None, 'bad input '+str(p))
    return a


def write(p, a):
    require(cv2.imwrite(str(p), a, [cv2.IMWRITE_PNG_COMPRESSION, 1]), p)


def sensor(d):
    return tuple([d[k] for k in ('fx', 'fy', 'cx', 'cy', 'lens', 'units')] + list(d['dist']))


def spread(items, count):
    return [items[i] for i in np.linspace(0, len(items)-1, min(count, len(items))).round().astype(int)]


def temporal(records, cam):
    """Estimate stationary tool silhouette and time-varying occluders from training only."""
    frames = spread(records, 17)
    rgb = np.stack([load(f['color'], 1) for f in frames])
    depth = np.stack([load(f['depth']).astype('f')*f['units'] for f in frames])
    if cam == 'wrist':
        near = ((depth < .12) | (depth > 2.3)).mean(0)
        static = (rgb.std(0).max(2) < 9)
        zstatic = depth.std(0) < .004
        exclude = (static & ((near > .5) | zstatic)) | ((near > .96) & (depth.mean(0) < .12))
        exclude = cv2.morphologyEx(exclude.astype('uint8'), cv2.MORPH_CLOSE, np.ones((11, 11), 'uint8'))
        return cv2.dilate(exclude, np.ones((9, 9), 'uint8')) == 0
    return np.median(rgb, 0).astype('uint8'), np.percentile(depth, 80, axis=0).astype('f')


def valid(d, cam, model):
    if cam == 'wrist':
        return model.copy()
    c, z = model
    rgb = load(d['color'], 1)
    depth = load(d['depth']).astype('f') * d['units']
    # RGB-only mask for registration is formed separately. Here depth also masks the moving arm.
    changing = (cv2.absdiff(rgb, c).max(2) > 35) | ((depth > 0) & (z > 0) & (depth < z - .025))
    return cv2.dilate(changing.astype('uint8'), np.ones((11, 11), 'uint8')) == 0


def fixed_registration(out, records, wrist_mask, color_median, phase):
    # None of these frames is held out. Freeze a deterministic subset before estimating the pose.
    folder = out / 'registration_input'
    folder.mkdir()
    rows = spread(records['wrist'], 20)
    val = set(range(2, len(rows), 5))
    selected = [(d, 'wrist', 'validation' if j in val else 'train') for j,d in enumerate(rows)]
    # Choose the least occluded frame by RGB alone. Fixed depth never enters selection or PnP.
    def score(d):
        return (cv2.absdiff(load(d['color'], 1), color_median).max(2) <= 35).sum()
    fd = max(spread(records['fixed'], 17), key=score)
    selected.append((fd, 'fixed', None))
    fixed_mask = cv2.dilate((cv2.absdiff(load(fd['color'],1), color_median).max(2)>35).astype('uint8'),
                            np.ones((11,11),'uint8')) == 0
    write(folder/'wrist_mask.png', wrist_mask.astype('uint8')*255)
    write(folder/'fixed_mask.png', fixed_mask.astype('uint8')*255)
    manifest = dict(run_id=out.name, phase=phase, wrist=[])
    for d, cam, role in selected:
        q = {k:v for k,v in d.items() if k in ('id','T_base_camera','fx','fy','cx','cy','dist','lens','units',
                                                 'depth_aligned_to_color')}
        for key in ('color', 'depth'):
            q[key] = cam+'_'+d['id']+'_'+key+'.png'
            shutil.copyfile(d[key], folder / q[key])
        q['valid_mask'] = cam+'_mask.png'
        if role:
            q['role'] = role
            manifest['wrist'].append(q)
        else:
            manifest['fixed'] = q
    save(folder/'manifest.json', manifest)
    reg = register(folder/'manifest.json', out/'registration')
    print('registration',reg['passed'],reg['reasons'],flush=True)
    return reg, fd


@lru_cache(8)
def centered(parameters, shape):
    """Map centered output pixels back into the measured lens using its own distortion."""
    height, width = shape
    w, h = SIZE
    v = object.__new__(View)
    v.f = np.asarray(parameters[:2], float)
    v.c = np.asarray(parameters[2:4], float)
    v.model = parameters[4].lower().split('.')[-1]
    v.dist = np.array(parameters[6:], float)
    require(v.model in ('brown_conrady','inverse_brown_conrady','none'), 'unsupported lens')
    require((v.f > 0).all() and (len(v.dist)==5 or not v.dist.size), 'invalid intrinsics')
    require(v.model!='none' or not v.dist.any(), 'nonzero pinhole distortion')
    fx, fy = v.f * [w/width, h/height]
    k = np.array([fx,fy,w/2,h/2])
    y,x = np.indices((h,w))
    rays = np.column_stack(((x.ravel()-k[2])/fx,(y.ravel()-k[3])/fy,np.ones(w*h)))
    uv = v.project_raw(rays).reshape(h,w,2).astype('f')
    inside = np.isfinite(uv).all(2) & (uv>=1).all(2) & (uv<[width-1,height-1]).all(2)
    uv[~inside] = -1
    return k, uv, inside


def rectify(d, mask):
    rgb = load(d['color'], 1)
    old = load(d['depth'])
    require(old.dtype == np.uint16 and old.shape == rgb.shape[:2] == mask.shape, 'unaligned RGB-D')
    require(d.get('depth_aligned_to_color',True) and 0 < d['units'] < .01, 'invalid depth metadata')
    k, uv, ok = centered(sensor(d), old.shape)
    rgb = cv2.remap(rgb, uv, None, cv2.INTER_LINEAR)
    z = cv2.remap(old, uv, None, cv2.INTER_NEAREST).astype('f') * d['units']
    validpix = ok & (cv2.remap(mask.astype('uint8'), uv, None, cv2.INTER_NEAREST) > 0)
    z[(z <= POLICY['depth_min_m']) | (z >= POLICY['depth_max_m']) | ~validpix] = 0
    return k, rgb, z, validpix


def samples(rgb, depth, k, t):
    # Suppress discontinuities, where aligned depth is least reliable.
    kernel = np.ones((3,3), 'uint8')
    span = cv2.dilate(depth, kernel) - cv2.erode(depth, kernel)
    y,x = np.where((depth[::3,::3] > 0) & (span[::3,::3] < .025))
    x,y = x*3,y*3
    xyz = np.c_[(x-k[2])/k[0], (y-k[3])/k[1], np.ones(len(x))] * depth[y,x,None]
    return np.column_stack((transform(t,xyz), rgb[y,x,::-1])).astype('f')


def fuse(sets):
    """One vote per voxel per observation. Prefer geometry seen in independent views."""
    arrays = []
    size = POLICY['voxel_m']
    for a in sets:
        _, ix = np.unique(np.floor(a[:,:3]/size).astype('i'), axis=0, return_index=True)
        arrays.append(a[ix])
    a = np.vstack(arrays)
    require(len(a) > 300, 'no valid RGB-D data')
    _, inv, counts = np.unique(np.floor(a[:,:3]/size).astype('i'), axis=0, return_inverse=True, return_counts=True)
    out = np.stack([np.bincount(inv.ravel(), weights=x)/counts for x in a.T],axis=1)
    strong = counts >= 2
    require(int(strong.sum()) >= 250, 'few cross-view surface voxels')
    # Keep some singly observed areas for PGSR initialization without calling them fused geometry.
    rng = np.random.default_rng(621)
    seed = np.flatnonzero(strong | (rng.random(len(out)) < .12))
    if len(seed) > POLICY['seed_limit']:
        seed = rng.choice(seed, POLICY['seed_limit'], replace=False)
    return out[seed],out[strong],counts[strong]


def write_colmap(dataset, rows, points):
    sp = dataset/'sparse'
    (sp/'0').mkdir(parents=True)
    camera_ids = {}
    images = []
    for j,r in enumerate(rows,1):
        k = tuple(r['K'])
        cid = camera_ids.setdefault(k,len(camera_ids)+1)
        t = np.linalg.inv(r['T_base_camera'])
        rv = cv2.Rodrigues(t[:3,:3])[0].ravel()
        angle = np.linalg.norm(rv)
        q = np.r_[np.cos(angle/2), rv * (np.sin(angle/2)/angle if angle else .5)]
        images.append(f'{j} '+' '.join(map(str,np.r_[q,t[:3,3]]))+f' {cid} '+r['name']+'.png\n\n')
    cameras = [f'{i} PINHOLE {SIZE[0]} {SIZE[1]} '+' '.join(map(str,k)) for k,i in camera_ids.items()]
    (sp/'cameras.txt').write_text('\n'.join(cameras)+'\n')
    (sp/'images.txt').write_text(''.join(images))
    np.savetxt(sp/'points3D.txt',np.c_[np.arange(1,len(points)+1),points,np.zeros(len(points))],
               fmt='%d %.7f %.7f %.7f %d %d %d %d')
    for nm in ['cameras.txt','images.txt','points3D.txt']:
        (sp/'0'/nm).symlink_to('../'+nm)
    save(sp/'0/depth_params.json',{r['name']:dict(scale=1.,offset=0.) for r in rows})
    save(dataset/'split.json',dict(train=[r['name'] for r in rows],test=[]))
    save(dataset/'poses.json',rows)


def training_stops(base, phase):
    require(phase in COUNTS, 'lighting cannot enter reconstruction')
    train = [i for i in range(COUNTS[phase]) if i not in TEST[phase]]
    extra = base/'supplement'
    if phase=='objects' and extra.exists():
        done=read(extra/'done.json')
        count=done['count']
        require(done['parked'] is True and 0<count<=12 and
                count==len(list(extra.glob('*/sample.json'))),'incomplete supplement')
        require(read(extra/'session.json')['site']==read(base/'objects/session.json')['site'],
                'supplement from different trial')
        require(read(base/'quality/decision_final.json')['allow_clear'] is True,
                'incomplete coverage verification')
        train.extend(range(COUNTS[phase],COUNTS[phase]+count))
    return train


def prepare(base, phase, out):
    train = training_stops(base,phase)
    save(out/'split_stops.json',dict(phase=phase,train=train,heldout=TEST[phase]))
    records = {cam:[record(base,phase,i,cam) for i in train] for cam in ('wrist','fixed')}
    for cam,items in records.items():
        require(len({sensor(r) for r in items})==1, cam+' intrinsics changed')
        require(len({r.get('serial') for r in items})==1, cam+' sensor changed')
    wm = temporal(records['wrist'],'wrist')
    fm = temporal(records['fixed'],'fixed')
    write(out/'wrist_valid.png',wm.astype('uint8')*255)
    np.savez_compressed(out/'fixed_reference.npz',color=fm[0],z=fm[1])
    reg, fd = fixed_registration(out, records, wm, fm[0], phase)
    cameras = [('wrist',d) for d in records['wrist']]
    if reg['passed']:
        cameras.append(('fixed',dict(fd,T_base_camera=reg['T_base_fixed'])))
    dataset = out/'dataset'
    for name in ('train_images','depth'):
        (dataset/name).mkdir(parents=True)
    pts, rows = [], []
    for cam,d in cameras:
        name = cam+'_'+d['id']
        k,rgb,z,mask = rectify(d,valid(d,cam,wm if cam=='wrist' else fm))
        require(mask.mean() > .12 and np.count_nonzero(z)>500, 'insufficient valid area '+name)
        t = rigid(d['T_base_camera'])
        pts.append(samples(rgb,z,k,t))
        write(dataset/'train_images'/(name+'.png'), np.dstack((rgb,mask.astype('uint8')*255)))
        np.savez_compressed(dataset/'depth'/(name+'.npz'),depth=z)
        rows.append(dict(name=name,stop=int(d['id']),cam=cam,K=k.tolist(),T_base_camera=t.tolist(),
                         valid_fraction=float(mask.mean()),depth_fraction=float((z>0).mean()),
                         raw_sha256={key:sha(Path(d[key])) for key in ('color','depth')}))
    seeds,points,counts = fuse(pts)
    write_colmap(dataset, rows, seeds)
    np.savez_compressed(out/'fusion.npz',xyz=points[:,:3].astype('f'),rgb=points[:,3:].astype('uint8'),views=counts)
    result = dict(phase=phase,policy=POLICY,train_stops=train,heldout_stops=TEST[phase],
                  train_views=len(rows),fixed_used=reg['passed'],registration_reasons=reg['reasons'],
                  seed_points=len(seeds),independent_voxels=len(points),poses_sha256=sha(dataset/'poses.json'),
                  registration_sha256=sha(out/'registration/result.json'))
    save(out/'prepared.json',result)
    print('prepared',phase,len(rows),len(seeds),len(points),flush=True)
    return result


def sampler_copy(out):
    src = (PGSR/'train.py').read_text()
    start = src.index('        # Equal total weight per camera')
    end = src.index('        # import ipdb', start)
    require("camera_orders[kind].pop()" in src[start:end], 'unknown training sampler')
    modified = src[:start] + """        # One vote per accepted frame. No fixed frame if registration failed.
        if not viewpoint_stack:
            viewpoint_stack = scene.getTrainCameras().copy()
            random.shuffle(viewpoint_stack)
        viewpoint_cam = viewpoint_stack.pop()
""" + src[end:]
    dest = out/'train_fresh.py'
    dest.write_text(modified)
    return dest


def train(out, gpu):
    m = read(out/'prepared.json')
    require(not (out/'model').exists(), 'fresh model directory required')
    require(m['heldout_stops']==list(TEST[m['phase']]) and not set(m['train_stops']).intersection(m['heldout_stops']), 'split')
    ds = out/'dataset'
    require(m['poses_sha256']==sha(ds/'poses.json'), 'pose change')
    split = read(ds/'split.json')
    require(not split['test'] and split['train']==[r['name'] for r in read(ds/'poses.json')], 'split change')
    occupied = subprocess.check_output(['nvidia-smi','--id='+str(gpu),'--query-compute-apps=pid','--format=csv,noheader'],text=True)
    require(not occupied.strip(), 'GPU occupied')
    env = dict(os.environ, CUDA_VISIBLE_DEVICES=str(gpu),PYTHONPATH=str(PGSR),PYTHONDONTWRITEBYTECODE='1',
               OMP_NUM_THREADS='2',MKL_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',HF_HUB_OFFLINE='1')
    script = sampler_copy(out)
    cmd=[sys.executable,'-B','-u',str(script),'-s',str(ds),'-m',str(out/'model'),
         '--images','train_images','--depths','depth','--resolution','1','--data_device','cpu',
         '--iterations','18000','--save_iterations','3000','6000','12000','18000',
         '--test_iterations','18000','--densify_until_iter','9000']
    save(out/'train_command.json',dict(command=cmd,source_sha256=sha(PGSR/'train.py'),sampler='one_vote_per_frame',script_sha256=sha(script),gpu=gpu))
    with (out/'pgsr.log').open('x') as f:
        subprocess.run(cmd,cwd=PGSR,env=env,stdout=f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,check=True)
    log=(out/'pgsr.log').read_text()
    expected = f"train_cam_infos {m['train_views']}, test_cam_infos 0"
    require(expected in log and 'Training complete.' in log, 'PGSR train audit')
    ply=out/'model/point_cloud/iteration_18000/point_cloud.ply'
    save(out/'model.json',dict(ply=str(ply),sha256=sha(ply),train_views=m['train_views'],selection='fixed 18000'))
    print('trained',ply,flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase',choices=COUNTS)
    parser.add_argument('--base',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--gpu',type=int,choices=(0,1))
    parser.add_argument('--stage',choices=('prepare','train','both'),default='prepare')
    args=parser.parse_args()
    out=args.out.resolve()
    start=time.monotonic()
    if args.stage!='train':
        out.mkdir(parents=True,exist_ok=False)
        prepare(args.base.resolve(),args.phase,out)
    if args.stage!='prepare':
        require(args.gpu is not None and read(out/'prepared.json')['phase']==args.phase,'training GPU or phase')
        train(out,args.gpu)
    print('elapsed_s',time.monotonic()-start,flush=True)


if __name__=='__main__':
    cv2.setNumThreads(2)
    main()
