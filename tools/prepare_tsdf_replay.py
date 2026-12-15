import sys,zipfile,csv,io,struct
import numpy as np
from analyze_native_mesh_depth import rotation
def prepare(source,target):
    z=zipfile.ZipFile(source)
    data=z.read('hybrid_cloud.ply');end=data.index(b'end_header\n')+11
    cloud=np.frombuffer(data,dtype=[('xyz','<f4',(3,)),('rgb','u1',(3,))],offset=end)
    measured=np.any(cloud['rgb']!=[235,175,70],axis=1)
    p=cloud['xyz'][measured]
    rows=[r for r in csv.DictReader(io.StringIO(z.read('depth_frames.csv').decode())) if r['saved']=='1']
    assert len(rows)%2==0
    with open(target,'wb') as o:
        o.write(struct.pack('<II',len(p),len(rows)//2));o.write(p.tobytes())
        for j,r in enumerate(rows):
            assert r['eye']==['left','right'][j%2]
            q=rotation([float(r[k]) for k in ('qx','qy','qz','qw')]).astype('<f4')
            o.write(struct.pack('<3f',*[float(r[k]) for k in ('tx','ty','tz')]))
            o.write(q.tobytes());o.write(np.tan([float(r[k]) for k in ('left','right','up','down')]).astype('<f4').tobytes())
            w,h=int(r['width']),int(r['height']);o.write(struct.pack('<ii',w,h))
            stem=f"depth_frame_{int(r['frame']):04d}_{r['eye']}_smooth"
            o.write(z.read(stem+'.f32'));o.write(z.read(stem+'.u8'))
if __name__=='__main__':prepare(sys.argv[1],sys.argv[2])
