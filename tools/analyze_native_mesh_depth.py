#!/usr/bin/env python3
"""Compare native depth projection hypotheses to a same-session V4.6 mesh.
Dependencies: numpy, scipy. Candidate triangle search is approximate; exact
point-to-triangle distances are evaluated for the nearest triangle centroids.
A low score is evidence of alignment, not proof of calibrated ground truth.
"""
import argparse
import csv
import io
import itertools
import json
import zipfile

import numpy as np
from scipy.spatial import cKDTree


def read_mesh(payload):
    end = payload.index(b'end_header\n') + len(b'end_header\n')
    header = payload[:end].decode('ascii')
    counts = {line.split()[1]: int(line.split()[2])
              for line in header.splitlines() if line.startswith('element ')}
    if 'format binary_little_endian 1.0' not in header:
        raise ValueError('Expected V4.6 binary PLY layout')
    vertex_dtype = np.dtype([('xyz','<f4',(3,)),('normal','<f4',(3,)),
                             ('rgb','u1',(3,)),('semantic','u1')])
    face_dtype = np.dtype([('count','u1'),('index','<i4',(3,))])
    v = np.frombuffer(payload, vertex_dtype, counts['vertex'], offset=end)
    f = np.frombuffer(payload, face_dtype, counts['face'],
                      offset=end + len(v)*vertex_dtype.itemsize)
    if not np.all(f['count'] == 3) or np.min(f['index']) < 0 or np.max(f['index']) >= len(v):
        raise ValueError('Invalid mesh face indices')
    return v['xyz'][f['index']].astype(np.float64)


def rotation(q):
    q=np.asarray(q,dtype=float); q/=np.linalg.norm(q)
    x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def project(row, depth, confidence, radial=False, flip=False, threshold=128, stride=4):
    h,w=depth.shape
    y,x=np.mgrid[0:h:stride,0:w:stride]
    z=depth[y,x];keep=np.isfinite(z)&(z>=.1)&(z<=6)&(confidence[y,x]>=threshold)
    z=z[keep].astype(float);x=x[keep];y=y[keep]
    l,r,u,d=np.tan([float(row[k]) for k in ('left','right','up','down')])
    if flip:u,d=d,u
    ray=np.stack([l+(r-l)*(x+.5)/w,u+(d-u)*(y+.5)/h,-np.ones_like(z)],axis=1)
    if radial:ray/=np.linalg.norm(ray,axis=1)[:,None]
    local=ray*z[:,None]
    rot=rotation([float(row[k]) for k in ('qx','qy','qz','qw')])
    trans=np.array([float(row[k]) for k in ('tx','ty','tz')])
    return local@rot.T+trans


def closest_candidate_distance(points, triangles, tree, k=16):
    if not len(points):return np.array([])
    k=min(k,len(triangles))
    _,ids=tree.query(points,k=k)
    if k==1:ids=ids[:,None]
    cand=triangles[ids]
    p=points[:,None,:]; a,b,c=(cand[:,:,i,:] for i in range(3))
    ab=b-a; ac=c-a; ap=p-a
    dot=lambda x,y:np.sum(x*y,axis=2)
    d00=dot(ab,ab);d01=dot(ab,ac);d11=dot(ac,ac)
    denom=d00*d11-d01*d01
    safe=np.where(denom>1e-18,denom,1)
    v=(d11*dot(ap,ab)-d01*dot(ap,ac))/safe
    w=(d00*dot(ap,ac)-d01*dot(ap,ab))/safe
    inside=(denom>1e-18)&(v>=0)&(w>=0)&(v+w<=1)
    plane=a+v[:,:,None]*ab+w[:,:,None]*ac
    dist=np.where(inside,dot(p-plane,p-plane),np.inf)
    for start,end in ((a,b),(b,c),(c,a)):
        vec=end-start;len2=dot(vec,vec)
        t=np.clip(dot(p-start,vec)/np.where(len2>1e-18,len2,1),0,1)
        q=start+t[:,:,None]*vec
        dist=np.minimum(dist,dot(p-q,p-q))
    return np.sqrt(np.min(dist,axis=1))


def stats(d):
    if len(d)==0:return dict(points=0,median_mm=None,p90_mm=None,within_5cm=None)
    return dict(points=int(len(d)),median_mm=float(np.median(d)*1000),
                p90_mm=float(np.percentile(d,90)*1000),within_5cm=float(np.mean(d<=.05)))


def analyse(path, stride):
    with zipfile.ZipFile(path) as z:
        names=set(z.namelist())
        mesh=read_mesh(z.read('scene_mesh.ply'))
        tree=cKDTree(mesh.mean(axis=1))
        rows=list(csv.DictReader(io.StringIO(z.read('depth_frames.csv').decode())))
        all_dist={}
        for row in rows:
            if row['saved']!='1':continue
            prefix=f"depth_frame_{int(row['frame']):04d}_{row['eye']}"
            h,w=int(row['height']),int(row['width'])
            for source in ('smooth','raw'):
                stem=prefix+'_'+source
                if stem+'.f32' not in names:continue
                depth=np.frombuffer(z.read(stem+'.f32'),'<f4').reshape(h,w)
                conf=(np.frombuffer(z.read(stem+'.u8'),'u1').reshape(h,w)
                      if stem+'.u8' in names else np.full((h,w),255,np.uint8))
                for radial,flip in itertools.product((False,True),repeat=2):
                    key=source+('_radial' if radial else '_axial')+('_bottom_up' if flip else '_top_down')
                    points=project(row,depth,conf,radial,flip,stride=stride)
                    d=closest_candidate_distance(points,mesh,tree)
                    all_dist.setdefault(key,[]).append(d)
        return dict(mesh_triangles=len(mesh),saved_eye_frames=sum(r['saved']=='1' for r in rows),
                    results={k:stats(np.concatenate(v)) for k,v in all_dist.items()},
                    caveat='Approximate nearest triangle candidates, incomplete mesh, occlusion and temporal differences can inflate residuals. Depth poses are runtime render poses and exposure times are recorded separately. Compare coverage and residuals; no automatic registration is performed.')


def self_test():
    tri=np.array([[[0,0,0],[2,0,0],[0,2,0]]],dtype=float)
    tree=cKDTree(tri.mean(axis=1))
    pts=np.array([[.5,.5,1],[2,2,0],[-1,0,0],[0,0,0]],float)
    assert np.allclose(closest_candidate_distance(pts,tri,tree),[1,np.sqrt(2),1,0])
    # Axial depth on a sloped plane, where flipping rows moves points off it.
    h=w=80
    row=dict(left='-.6',right='.6',up='.6',down='-.6',
             tx='0',ty='0',tz='0',qx='0',qy='0',qz='0',qw='1')
    y,x=np.mgrid[:h,:w];ray_y=np.tan(.6)*(1-2*(y+.5)/h)
    depth=2/(1+.4*ray_y)
    c=np.full((h,w),255,np.uint8)
    good=project(row,depth,c);bad=project(row,depth,c,flip=True)
    assert np.max(np.abs(good[:,2]-.4*good[:,1]+2))<1e-9
    assert np.median(np.abs(bad[:,2]-.4*bad[:,1]+2))>.1
    print('Native mesh distance and projection tests passed.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('zip',nargs='?');p.add_argument('--stride',type=int,default=4)
    p.add_argument('--self-test',action='store_true');a=p.parse_args()
    if a.self_test:self_test()
    if a.zip:print(json.dumps(analyse(a.zip,a.stride),indent=2))
    elif not a.self_test:p.error('provide a ZIP or --self-test')
