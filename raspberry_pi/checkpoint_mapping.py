"""Stopped-scan local ICP and saved occupancy checkpoints (not global SLAM)."""
import json
import math
from pathlib import Path
import numpy as np
from navigation import Grid, wrap


def transform(points, pose):
    c,s=math.cos(pose[2]),math.sin(pose[2])
    return np.asarray(points) @ np.array([[c,s],[-s,c]]) + np.asarray(pose[:2])


def match_scan(previous, current, previous_pose, predicted_pose, least=60):
    """Trimmed point-to-line SE(2) ICP, odometry seed, bounded correction.

    Requires geometric spread, correspondence coverage and residual checks.
    `least`: returns needed in both scans; three quarters of that must fit a surface.
    Repetitive scenes can still be ambiguous; this is local registration only.
    """
    source=np.asarray(current.points,dtype=float)[::max(1,math.ceil(len(current.points)/400))]
    target=transform(np.asarray(previous.points,dtype=float)[::max(1,math.ceil(len(previous.points)/400))],previous_pose)
    if len(source)<least or len(target)<least or not np.isfinite(source).all() or not np.isfinite(target).all():
        raise RuntimeError('Insufficient scan points for correction')
    before=target-np.roll(target,1,axis=0);after=np.roll(target,-1,axis=0)-target
    tangent=before+after;length=np.linalg.norm(tangent,axis=1)
    valid=(length>1e-6)&(np.linalg.norm(before,axis=1)<0.25)&(np.linalg.norm(after,axis=1)<0.25)
    normals=np.column_stack((-tangent[:,1],tangent[:,0]))/np.maximum(length[:,None],1e-9)
    pose=np.asarray(predicted_pose,dtype=float).copy()
    def pairs(p):
        moved=transform(source,p)
        distances=((moved[:,None,:]-target[None,:,:])**2).sum(axis=2)
        idx=distances.argmin(axis=1);errors=np.sqrt(distances[np.arange(len(source)),idx])
        near=errors<0.20
        good=near&valid[idx]
        # Far returns stand too wide apart to give a surface direction. They still show
        # that both scans see the same place, so overlap and direction count separately.
        if good.sum()<.75*least or near.mean()<0.65:
            raise RuntimeError('Low scan overlap; correction rejected')
        # Trim within surface-normal groups. Global trimming can discard every
        # end-wall return in a narrow corridor because the long side walls have
        # smaller nearest-neighbour errors, destroying longitudinal observability.
        groups=np.floor(np.mod(np.arctan2(normals[idx,1],normals[idx,0]),math.pi)/math.pi*8).astype(int)
        keep=np.zeros(len(source),dtype=bool)
        for group in np.unique(groups[good]):
            subset=good & (groups==group)
            cutoff=np.quantile(errors[subset],0.85)
            keep |= subset & (errors<=cutoff)
        return moved[keep],target[idx[keep]],normals[idx[keep]],errors,idx,good,near
    converged=False
    recent=[]
    for _ in range(35):
        a,b,n,_,_,_,_=pairs(pose)
        local=a-pose[:2]
        jacobian=np.column_stack((n[:,0],n[:,1],-n[:,0]*local[:,1]+n[:,1]*local[:,0]))
        eigen=np.linalg.eigvalsh(jacobian.T@jacobian/len(a))
        if eigen[0]<0.001 or eigen[0]/eigen[-1]<0.001:
            raise RuntimeError('Unobservable scan geometry; correction rejected')
        delta=np.linalg.lstsq(jacobian,-np.sum(n*(a-b),axis=1),rcond=None)[0]
        pose[:2]+=delta[:2];pose[2]=wrap(pose[2]+delta[2])
        if np.linalg.norm(delta[:2])<0.0005 and abs(delta[2])<0.0003:
            converged=True;break
        recent.append(pose.copy())
        if len(recent)>5:recent.pop(0)
        if len(recent)==5:
            # Noisy real scans may alternate nearest neighbours by millimetres.
            # Accept a bounded stable pose cluster, then retain all final overlap,
            # residual, observability and correction-magnitude checks below.
            cluster=np.asarray(recent)
            angles=np.asarray([wrap(a-cluster[0,2]) for a in cluster[:,2]])
            if (np.max(np.linalg.norm(cluster[:,:2]-cluster[:,:2].mean(axis=0),axis=1))<0.003
                    and np.ptp(angles)<0.005):
                pose[:2]=cluster[:,:2].mean(axis=0)
                pose[2]=wrap(cluster[0,2]+angles.mean())
                converged=True;break
    _,_,_,errors,idx,good,near=pairs(pose)
    rmse=float(np.sqrt(np.mean(errors[good]**2)))
    correction=math.dist(pose[:2],predicted_pose[:2])
    yaw=abs(wrap(pose[2]-predicted_pose[2]))
    if not converged or rmse>0.055 or correction>0.12 or yaw>math.radians(8) or len(set(idx[good]))/good.sum()<0.55:
        raise RuntimeError(f'Scan correction rejected: converged={converged}, residual={rmse:.3f}m, '
                           f'correction={correction:.3f}m, yaw={math.degrees(yaw):.1f}deg, '
                           f'unique_pairs={len(set(idx[good]))/good.sum():.2f}')
    return tuple(pose),{'rmse_m':rmse,'overlap':float(near.mean()),'translation_correction_m':correction,'yaw_correction_rad':yaw}


def save_checkpoint(directory, number, grid, pose, predicted, scan, path, match):
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    stem=f'checkpoint_{number:04d}'
    np.savez_compressed(directory/(stem+'.npz'),free=grid.free,occupied=grid.occupied,
                        allowed=grid.allowed,scan=np.asarray(scan.points),pose=pose)
    # ROS-style trinary occupancy image and YAML metadata; image top is +world y.
    pixels=np.full(grid.free.shape,205,dtype=np.uint8)
    pixels[grid.free]=254;pixels[grid.occupied]=0
    with open(directory/(stem+'.pgm'),'wb') as stream:
        stream.write(f'P5\n{grid.n} {grid.n}\n255\n'.encode());stream.write(np.flipud(pixels).tobytes())
    (directory/(stem+'.yaml')).write_text(
        f'image: {stem}.pgm\nresolution: {grid.res}\norigin: [{grid.origin}, {grid.origin}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n',encoding='utf-8')
    data={'checkpoint':number,'pose':pose,'odometry_prediction':predicted,'match':match,'path':path,
          'resolution':grid.res,'origin':[grid.origin,grid.origin]}
    (directory/(stem+'.json')).write_text(json.dumps(data,indent=2),encoding='utf-8')
    return data


def build_checkpoint(cfg, previous, scan, predicted, old_grid, goal, directory, number):
    pose,match=predicted,None
    if previous:
        pose,match=match_scan(previous[0],scan,previous[1],predicted)
    grid=Grid(cfg)
    grid.free[:]=old_grid.free;grid.occupied[:]=old_grid.occupied
    grid.update(pose,scan)
    path=grid.plan(pose,goal)
    data=save_checkpoint(directory,number,grid,pose,predicted,scan,path,match)
    return grid,pose,path,data
