"""Prepare a private V4.8+ device ZIP for the V4.9 host replay."""
import sys,zipfile,csv,io,struct
import numpy as np
from analyze_native_mesh_depth import rotation
def prepare(source,target):
    z=zipfile.ZipFile(source)
    def mesh(name,is_native):
        b=z.read(name);end=b.index(b'end_header\n')+11
        counts={x.split()[1]:int(x.split()[2]) for x in b[:end].decode().splitlines() if x.startswith('element ')}
        dtype=[('xyz','<f4',(3,)),('normal','<f4',(3,)),('rgb','u1',(3,)),('semantic','u1')] if is_native else [('xyz','<f4',(3,)),('rgb','u1',(3,))]
        v=np.frombuffer(b,dtype=dtype,count=counts['vertex'],offset=end)
        f=np.frombuffer(b,dtype=[('n','u1'),('idx','<u4',(3,))],count=counts['face'],offset=end+v.nbytes)
        assert np.all(f['n']==3) and f['idx'].max()<len(v) and np.isfinite(v['xyz']).all()
        return v,f
    tv,tf=mesh('tsdf_mesh.ply',False);nv,nf=mesh('scene_mesh.ply',True)
    rows=[r for r in csv.DictReader(io.StringIO(z.read('depth_frames.csv').decode())) if r['saved']=='1']
    assert len(rows)%2==0
    with open(target,'wb') as o:
        o.write(struct.pack('<IIIII',len(tv),len(tf),len(nv),len(nf),len(rows)//2))
        o.write(tv['xyz'].copy().tobytes());o.write(tf['idx'].copy().tobytes())
        o.write(nv['xyz'].copy().tobytes());o.write(nv['semantic'].copy().tobytes());o.write(nf['idx'].copy().tobytes())
        names=set(z.namelist())
        for j,r in enumerate(rows):
            assert r['eye']==['left','right'][j%2]
            q=rotation([float(r[k]) for k in ('qx','qy','qz','qw')]).astype('<f4')
            o.write(struct.pack('<3f',*[float(r[k]) for k in ('tx','ty','tz')]))
            o.write(q.tobytes());o.write(np.tan([float(r[k]) for k in ('left','right','up','down')]).astype('<f4').tobytes())
            w,h=int(r['width']),int(r['height']);o.write(struct.pack('<ii',w,h))
            stem=f"depth_frame_{int(r['frame']):04d}_{r['eye']}"
            stem+='_smooth' if stem+'_smooth.f32' in names else '_raw'
            o.write(z.read(stem+'.f32'));o.write(z.read(stem+'.u8') if stem+'.u8' in names else bytes([255])*(w*h))
if __name__=='__main__':prepare(sys.argv[1],sys.argv[2])
