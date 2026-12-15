import argparse,zipfile,io,csv,numpy as np
from scipy.spatial import cKDTree
from analyze_native_mesh_depth import read_mesh,project,rotation,closest_candidate_distance
parser=argparse.ArgumentParser(description='Alternating stereo-pair holdout test for the V4.7 fusion rules. Requires numpy and scipy.')
parser.add_argument('zip'); parser.add_argument('--stride',type=int,default=2); args=parser.parse_args()
z=zipfile.ZipFile(args.zip)
tri=read_mesh(z.read('scene_mesh.ply')); tree=cKDTree(tri.mean(axis=1))
pairs={}
for r in csv.DictReader(io.StringIO(z.read('depth_frames.csv').decode())):
    if r['saved']!='1':continue
    stem=f"depth_frame_{int(r['frame']):04d}_{r['eye']}"
    source="smooth" if stem+"_smooth.f32" in z.namelist() else "raw"
    stem+="_"+source
    shape=(int(r["height"]),int(r["width"]))
    d=np.frombuffer(z.read(stem+".f32"),"<f4").reshape(shape)
    c=np.frombuffer(z.read(stem+".u8"),"u1").reshape(shape) if stem+".u8" in z.namelist() else np.full(shape,255,np.uint8)
    pairs.setdefault(int(r['frame']),[]).append((r,d,c))
def pair_vote(p, views):
    support=np.zeros(len(p),bool);conflict=np.zeros(len(p),bool)
    for r,d,c in views:
        R=rotation([float(r[k]) for k in ('qx','qy','qz','qw')]);t=[float(r[k]) for k in ('tx','ty','tz')]
        q=(p-t)@R; zz=-q[:,2]; l,rr,u,dd=np.tan([float(r[k]) for k in ('left','right','up','down')])
        zzsafe=np.maximum(zz,.001)
        h,w=d.shape
        x=(q[:,0]/zzsafe-l)/(rr-l)*w;y=(q[:,1]/zzsafe-u)/(dd-u)*h
        good=(zz>.1)&(zz<=6)&(x>=1)&(x<w-1)&(y>=1)&(y<h-1)
        ii=np.where(good)[0]; xx=x[ii].astype(int);yy=y[ii].astype(int);az=zz[ii];tol=np.maximum(.02,.012*az)
        center=d[yy,xx];valid=np.isfinite(center)&(center>=.1)&(center<=6)&(c[yy,xx]>=128)
        support[ii]|=valid&(abs(center-az)<=tol)
        front=valid&(center>az+1.5*tol)
        for dx,dy in [(0,1),(0,-1),(1,0),(-1,0)]:
            a=d[yy+dy,xx+dx];front&=np.isfinite(a)&(a>=.1)&(a<=6)&(c[yy+dy,xx+dx]>=128)&(a>az+1.5*tol)
        conflict[ii]|=front
    return support,conflict&~support
def votes(p,ps):
    s=np.zeros(len(p),np.uint8);c=s.copy()
    for pair in ps:
        a,b=pair_vote(p,pair);s+=a;c+=b
    return s,c
def agg(p):
    keys=np.floor(p/.01).astype(np.int32);_,i,inv,c=np.unique(keys,axis=0,return_index=True,return_inverse=True,return_counts=True)
    return np.stack([np.bincount(inv,weights=p[:,j])/c for j in range(3)],axis=1)
vals=[p for _,p in sorted(pairs.items()) if len(p)==2]
if len(vals)<4:raise SystemExit("Need at least four complete stereo keyframes")
train=vals[::2];test=vals[1::2]
p=agg(np.concatenate([project(r,d,c,stride=args.stride) for pair in train for r,d,c in pair]))
s,c=votes(p,train);hs,hc=votes(p,test)
dist=np.concatenate([closest_candidate_distance(p[i:i+10000],tri,tree,k=24) for i in range(0,len(p),10000)])
for margin in [.035,.05,.07]:
    for minframes in [2,3]:
        mask=((s>=minframes)&(c<s))|((dist<=margin)&(s>=1)&(c==0))
        print(margin,minframes,'n',mask.sum(),'ret%',mask.mean()*100,'median_mesh',np.median(dist[mask])*100,'heldout support',np.mean(hs[mask]>=1)*100,'heldout conflict',np.mean(hc[mask]>=1)*100,'far retained',((dist>.07)&mask).sum(),flush=True)
print('baseline',len(p),np.median(dist)*100,np.mean(hs>=1)*100,np.mean(hc>=1)*100,'far',sum(dist>.07))
