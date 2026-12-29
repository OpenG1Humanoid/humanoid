import numpy as np,time
try:
    import open3d as o3d
    def SDFf(m):
        s=o3d.t.geometry.RaycastingScene();s.add_triangles(o3d.core.Tensor(np.asarray(m.vertices,np.float32)),o3d.core.Tensor(np.asarray(m.faces,np.uint32)))
        def f(P):  # + inside
            P=np.asarray(P,np.float32);o=np.empty(len(P),np.float32)
            for i in range(0,len(P),2000000):o[i:i+2000000]=s.compute_signed_distance(o3d.core.Tensor(P[i:i+2000000]),nsamples=3).numpy()
            return -o
        return f
    K='o3d'
except Exception as e:
    import igl
    print('igl',e)
    def SDFf(m):
        V=np.asarray(m.vertices,float);F=np.asarray(m.faces,np.int64)
        def f(P):
            r=igl.signed_distance(np.asarray(P,float),V,F,sign_type=igl.SIGNED_DISTANCE_TYPE_FAST_WINDING_NUMBER)
            return -np.asarray(r[0],np.float32)
        return f
    K='igl'
if __name__=='__main__':
    import trimesh
    m=trimesh.load('out/left_knee_link_ankle.stl');f=SDFf(m);P=np.random.rand(500000,3)*(m.extents)+m.bounds[0];t=time.time();d=f(P);print(K,time.time()-t,d.min(),d.max(),'vol',(d>0).mean()*np.prod(m.extents)/1000)
