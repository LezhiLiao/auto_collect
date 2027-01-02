"""Training-only TSDF and cross-phase visibility checks, in robot base metres."""
import argparse
from pathlib import Path

import cv2
import numpy as np

from .build_scene import SIZE, TEST, load, read
from .register_fixed import require, save, sha, transform

VOXEL=.0035
TRUNC=.0175


def training(out):
    meta=read(out/'prepared.json')
    ds=out/'dataset'
    require(sha(ds/'poses.json')==meta['poses_sha256'], 'pose digest changed')
    rows=read(ds/'poses.json')
    require(all(r['stop'] not in TEST[meta['phase']] for r in rows), 'unexpected test pose')
    require(all(r['cam']=='wrist' or meta['fixed_used'] for r in rows),'registration gate')
    return rows


def fuse_tsdf(out):
    import open3d as o3d
    rows=training(out)
    folder=out/'geometry'
    folder.mkdir(exist_ok=False)
    ds=out/'dataset'
    integration=o3d.pipelines.integration
    volume=integration.ScalableTSDFVolume(voxel_length=VOXEL,sdf_trunc=TRUNC,
                                          color_type=integration.TSDFVolumeColorType.RGB8)
    width,height=SIZE
    for r in rows:
        name=r['name']
        rgb=load(ds/'train_images'/(name+'.png'))
        with np.load(ds/'depth'/(name+'.npz')) as f:
            z=f['depth'].astype('float32')
        require(np.all(z[rgb[:,:,3]==0]==0),'nonzero masked depth')
        image=o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(np.ascontiguousarray(rgb[:,:,2::-1])),
            o3d.geometry.Image(z),depth_scale=1.,depth_trunc=2.3,convert_rgb_to_intensity=False)
        intr=o3d.camera.PinholeCameraIntrinsic(width,height,*r['K'])
        volume.integrate(image,intr,np.linalg.inv(r['T_base_camera']))
    mesh=volume.extract_triangle_mesh()
    mesh.compute_vertex_normals()
    require(len(mesh.triangles)>0,'empty TSDF surface')
    mesh_path=folder/'surface.ply'
    require(o3d.io.write_triangle_mesh(str(mesh_path),mesh),'mesh write')
    with np.load(out/'fusion.npz') as f:
        cloud=o3d.geometry.PointCloud()
        cloud.points=o3d.utility.Vector3dVector(f['xyz'].astype(float))
        cloud.colors=o3d.utility.Vector3dVector(f['rgb'].astype(float)/255)
    require(o3d.io.write_point_cloud(str(folder/'multiview.ply'),cloud),'point cloud write')
    report=dict(voxel_m=VOXEL,sdf_trunc_m=TRUNC,training_images=len(rows),vertices=len(mesh.vertices),
                triangles=len(mesh.triangles),mesh=str(mesh_path),mesh_sha256=sha(mesh_path),
                multiview_points=len(cloud.points),scope='observed surface only, no completion or watertightness claim')
    save(folder/'result.json',report)
    print(report,flush=True)


def change_votes(xyz, bg, rows):
    """A surface disappeared if empty-phase rays repeatedly see behind it."""
    width,height=SIZE
    behind=np.zeros(len(xyz),np.uint16)
    same=np.zeros_like(behind)
    occluded=np.zeros_like(behind)
    for r in rows:
        with np.load(bg/'dataset/depth'/(r['name']+'.npz')) as f:
            z=f['depth']
        t=np.asarray(r['T_base_camera'])
        cam=(xyz-t[:3,3])@t[:3,:3]
        ids=np.flatnonzero(cam[:,2]>.12)
        q=cam[ids]
        fx,fy,cx,cy=r['K']
        uv=np.rint(q[:,:2]/q[:,2,None]*[fx,fy]+[cx,cy]).astype(int)
        ok=((uv>=1)&(uv<[width-1,height-1])).all(1)
        ids=ids[ok]
        u,v=uv[ok].T
        measured=z[v,u]
        dz=measured-cam[ids,2]
        margin=.009+.006*np.square(cam[ids,2])
        good=measured>0
        behind[ids]+=good & (dz>margin)
        same[ids]+=good & (np.abs(dz)<=margin)
        occluded[ids]+=good & (dz < -margin)
    return behind,same,occluded


def cloud(path,x,c):
    import open3d as o3d
    obj=o3d.geometry.PointCloud()
    obj.points=o3d.utility.Vector3dVector(x.astype(float))
    obj.colors=o3d.utility.Vector3dVector(c.astype(float)/255)
    require(o3d.io.write_point_cloud(str(path),obj),'point cloud write')


def changes(obj,bg,dest,names=None):
    require(read(obj/'prepared.json')['phase']=='objects' and read(bg/'prepared.json')['phase']=='background','wrong phases')
    training(obj)
    rows=training(bg)
    with np.load(obj/'fusion.npz') as f:
        xyz,rgb=f['xyz'],f['rgb']
    dest.mkdir(parents=True,exist_ok=False)
    behind,same,occluded=change_votes(xyz,bg,rows)
    keep=(behind>=2)&(behind>2*same)
    np.savez_compressed(dest/'evidence.npz',xyz=xyz,rgb=rgb,behind=behind,same=same,occluded=occluded,changed=keep)
    pts,col=xyz[keep],rgb[keep]
    if len(pts):
        cloud(dest/'changes.ply',pts,col)
    summary=dict(observed=len(xyz),changed=len(pts),objects={},training_only=True,
                 rule='empty depth exceeds candidate depth by 9 mm + 6 mm/m² times z² in >=2 frames and more than twice the unchanged votes')
    if names is not None and len(pts):
        regions=read(names)['objects']
        summary['region_sha256']=sha(names)
        summary['label_policy']='Current-run coarse regions for naming only. Ambiguous overlapping boxes use nearest normalized centre.'
        keys=list(regions)
        distances=[]
        for key in keys:
            require(key.isidentifier(),'invalid instance label')
            lo,hi=np.asarray(regions[key]['coarse_keepout_m'])
            c=np.asarray(regions[key]['estimated_center_m'])
            require(np.all(hi>lo),'empty region')
            inside=np.all((pts>=lo)&(pts<=hi),axis=1)
            distances.append(np.where(inside,np.linalg.norm((pts-c)/(hi-lo),axis=1),np.inf))
        cost=np.stack(distances,1)
        labels=np.argmin(cost,axis=1)
        labels[np.min(cost,axis=1)==np.inf]=-1
        summary['unnamed_points']=int((labels<0).sum())
        for i,key in enumerate(keys):
            region=labels==i
            x=pts[region]
            rec=summary['objects'][key]=dict(points=len(x),status='insufficient')
            if len(x)<30:
                continue
            lower,upper=np.percentile(x,[2,98],axis=0)
            cloud(dest/(key+'.ply'),x,col[region])
            rec.update(status='candidate',median_m=np.median(x,axis=0).tolist(),
                       bounds_p02_p98_m=[lower.tolist(),upper.tolist()],sha256=sha(dest/(key+'.ply')))
    save(dest/'result.json',summary)
    print(summary,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',type=Path)
    parser.add_argument('--objects',type=Path)
    parser.add_argument('--background',type=Path)
    parser.add_argument('--regions',type=Path)
    parser.add_argument('--out',type=Path)
    args=parser.parse_args()
    if args.scene:
        fuse_tsdf(args.scene.resolve())
    else:
        require(args.objects and args.background and args.out,'need both reconstructed phases and output path')
        changes(args.objects.resolve(),args.background.resolve(),args.out.resolve(),args.regions)
