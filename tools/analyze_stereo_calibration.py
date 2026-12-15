#!/usr/bin/env python3
"""Compare projection hypotheses for V4.4 calibration ZIPs. Requires numpy."""
import argparse
import csv
import io
import itertools
import json
import zipfile

import numpy as np


def rotation(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def camera(row, depth, confidence):
    h, w = depth.shape
    return dict(depth=depth, confidence=confidence,
                t=np.array([float(row[k]) for k in ('tx','ty','tz')]),
                R=rotation(np.array([float(row[k]) for k in ('qx','qy','qz','qw')])),
                f=np.tan([float(row[k]) for k in ('left','right','up','down')]),
                h=h, w=w)


def rays(cam, x, y, flip):
    l, r, u, d = cam['f']
    if flip:
        u, d = d, u
    return np.stack((l+(r-l)*(x+.5)/cam['w'],
                     u+(d-u)*(y+.5)/cam['h'], -np.ones_like(x)), axis=-1)


def points(cam, x, y, radial, flip):
    v = rays(cam, x, y, flip)
    if radial:
        v /= np.linalg.norm(v, axis=-1, keepdims=True)
    return v * cam['depth'][y,x,None]


def valid(cam, threshold):
    d = cam['depth']
    return np.isfinite(d) & (d >= .1) & (d <= 6) & (cam['confidence'] >= threshold)


def compare(a, b, radial, flip, threshold=128, stride=3):
    # Compare only pixels whose projections lie inside the other eye and have
    # a valid, continuous target neighbourhood. Keep large residuals visible
    # in the metrics instead of discarding them as automatic "occlusions".
    yy, xx = np.mgrid[2:a['h']-2:stride, 2:a['w']-2:stride]
    ok = valid(a,threshold)[yy,xx]
    x, y = xx[ok], yy[ok]
    pa = points(a,x,y,radial,flip)
    pb = (pa @ a['R'].T + a['t'] - b['t']) @ b['R']
    l,r,u,d = b['f']
    if flip:
        u,d=d,u
    front = -pb[:,2] > .05
    pb=pb[front]
    fx=(pb[:,0]/-pb[:,2]-l)/(r-l)*b['w']-.5
    fy=(pb[:,1]/-pb[:,2]-u)/(d-u)*b['h']-.5
    inside=(fx>=1)&(fx<b['w']-2)&(fy>=1)&(fy<b['h']-2)
    pb=pb[inside]
    fx,fy=fx[inside],fy[inside]
    xi,yi=np.rint(fx).astype(int),np.rint(fy).astype(int)
    db=b['depth']; vb=valid(b,threshold)
    # Reject target depth discontinuities; do not reject on cross-eye residual.
    good=vb[yi,xi].copy()
    for dx,dy in ((-1,0),(1,0),(0,-1),(0,1)):
        good &= vb[yi+dy,xi+dx] & (np.abs(db[yi+dy,xi+dx]-db[yi,xi])<.06)
    pb,xi,yi=pb[good],xi[good],yi[good]
    center=points(b,xi,yi,radial,flip)
    dx=points(b,xi+1,yi,radial,flip)-points(b,xi-1,yi,radial,flip)
    dy=points(b,xi,yi+1,radial,flip)-points(b,xi,yi-1,radial,flip)
    normal=np.cross(dx,dy)
    nn=np.linalg.norm(normal,axis=1)
    good=nn>1e-9
    normal=normal[good]/nn[good,None]
    residual=np.sum((pb[good]-center[good])*normal,axis=1)
    # Keep sign consistently facing the camera.
    facing=np.sum(normal*center[good],axis=1)>0
    residual[facing]*=-1
    absr=np.abs(residual)
    return dict(samples=int(len(x)), projected=int(inside.sum()),
                compared=int(len(absr)), residual=residual,
                near_surface_fraction=float(np.mean(absr<=.03)) if len(absr) else None)


def stats(res):
    if not len(res):
        return dict(median_abs_mm=None,p90_abs_mm=None,median_signed_mm=None,
                    near_surface_fraction=None)
    return dict(median_abs_mm=float(np.median(np.abs(res))*1000),
                p90_abs_mm=float(np.percentile(np.abs(res),90)*1000),
                median_signed_mm=float(np.median(res)*1000),
                near_surface_fraction=float(np.mean(np.abs(res)<=.03)))


def analyse(path,threshold):
    with zipfile.ZipFile(path) as z:
        names=set(z.namelist())
        rows=list(csv.DictReader(io.StringIO(z.read('poses.csv').decode())))
        frames={}
        for row in rows:
            frame=int(row['frame']); eye=row['eye']
            stem=f'frame_{frame:06d}_{eye}'
            if stem+'.f32' not in names:
                continue
            shape=int(row['height']),int(row['width'])
            depth=np.frombuffer(z.read(stem+'.f32'),dtype='<f4').reshape(shape)
            confidence=(np.frombuffer(z.read(stem+'.u8'),dtype='u1').reshape(shape)
                        if stem+'.u8' in names else np.full(shape,255,dtype='u1'))
            frames.setdefault(frame,{})[eye]=camera(row,depth,confidence)
        frames={k:v for k,v in frames.items() if set(v)=={'left','right'}}
        results={}
        for radial,flip in itertools.product((False,True),repeat=2):
            label=('radial' if radial else 'axial')+('_bottom_up' if flip else '_top_down')
            dirs=[]
            for frame,pair in frames.items():
                for src,dst in [('left','right'),('right','left')]:
                    c=compare(pair[src],pair[dst],radial,flip,threshold)
                    dirs.append((frame,src,c))
            if not dirs:
                continue
            pooled=np.concatenate([c['residual'] for _,_,c in dirs])
            results[label]=dict(**stats(pooled),compared=sum(c['compared'] for _,_,c in dirs),
                sampled=sum(c['samples'] for _,_,c in dirs),
                projected=sum(c['projected'] for _,_,c in dirs),
                per_direction=[dict(frame=f,source=src,**stats(c['residual']),
                                    compared=c['compared'],sampled=c['samples'],projected=c['projected'])
                               for f,src,c in dirs])
        return dict(paired_frames=len(frames),threshold=threshold,results=results,
                    caveat='Render viewpoint is assumed to be depth camera geometry. Host read windows are not exposure timestamps. Residuals can include occlusions, calibration errors and genuine non-correspondence; compare overlap and coverage as well as errors.')


def self_test():
    # Simulate two views of the same slanted world plane with axial depth.
    cams=[]
    w,h=160,120
    for x in (-.033,.033):
        cam=dict(h=h,w=w,t=np.array([x,0.,0.]),R=np.eye(3),f=np.array([-.9,.9,.7,-.7]),
                 confidence=np.full((h,w),255,dtype=np.uint8))
        yy,xx=np.mgrid[:h,:w]
        ray=rays(cam,xx,yy,False)
        n=np.array([.2,.3,1.])
        cam['depth']=(-2-cam['t']@n)/(ray@n)
        cams.append(cam)
    correct=compare(*cams,False,False)['residual']
    wrong=compare(*cams,True,False)['residual']
    wrong_flip=compare(*cams,False,True)['residual']
    assert len(correct)>500 and np.max(np.abs(correct))<1e-9
    assert np.median(np.abs(wrong))>.001
    # A simultaneously flipped scene can still be self-consistent; no claim
    # that a stereo agreement metric alone identifies vertical orientation.
    print('Synthetic plane test passed:', stats(correct), stats(wrong), stats(wrong_flip))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('zip',nargs='?')
    parser.add_argument('--threshold',type=int,default=128)
    parser.add_argument('--self-test',action='store_true')
    args=parser.parse_args()
    if args.self_test:
        self_test()
    if args.zip:
        print(json.dumps(analyse(args.zip,args.threshold),indent=2))
    elif not args.self_test:
        parser.error('provide a calibration ZIP or --self-test')
