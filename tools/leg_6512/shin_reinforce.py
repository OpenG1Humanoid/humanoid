"""Reinforced OpenG1 shin for two 6512 ankle actuators.
usage: python3 shin_reinforce.py <output folder> [folder with *_knee_link_integrated.stl]      (needs numpy scipy trimesh manifold3d scikit-image open3d)
Starts from shin_source/left_knee_link_ankle.stl (the plain re-cut G1 shin); the right shin is its mirror.
shin_source/clearance.npz holds the swept space of the thigh (knee -5..150 deg) and foot (pitch -50..30, roll +-15 deg)."""
import os,sys
HERE=os.path.dirname(os.path.abspath(__file__));sys.path.insert(0,HERE)
OUT=sys.argv[1] if len(sys.argv)>1 else 'out'
import numpy as np,trimesh,manifold3d as mf
_a=sys.argv;sys.argv=['x',HERE,OUT];import recut as rc;sys.argv=_a
from sdf import SDFf
import ankle
from scipy import ndimage as ndi
from skimage import measure
add,xb=rc.add,rc.xb
ANK=-300.01
H=1.0;LO=np.array([-66.,-40,-328]);NN=np.array([136,86,374])
X=[LO[i]+H*np.arange(NN[i]) for i in range(3)]
P=np.stack(np.meshgrid(*X,indexing='ij'),-1).reshape(-1,3).astype(np.float32);SH=tuple(NN)
XX,YY,ZZ=(P[:,i].reshape(SH) for i in range(3))
def tm(M):
    g=M.to_mesh();return trimesh.Trimesh(np.asarray(g.vert_properties)[:,:3],np.asarray(g.tri_verts),process=False)
def S(M):return SDFf(tm(M) if isinstance(M,mf.Manifold) else M)(P).reshape(SH)
def smax(a,b,k): h=np.clip(k-np.abs(a-b),0,None)/k;return np.maximum(a,b)+h*h*k/4
def resample(k,H0=1.5,lo0=np.array([-78.,-48,-330])): return ndi.map_coordinates(k.reshape(102,66,256),((P-lo0)/H0).T,order=1,mode='nearest').reshape(SH)
smin=lambda a,b,k:-smax(-a,-b,k)
def slice_pts(z,xb_,xf,hy,r,n=10):
    t=np.linspace(0,np.pi/2,n);o=[]
    for sx,sy in((1,1),(-1,1),(-1,-1),(1,-1)):
        cx=(xf-r) if sx>0 else (xb_+r);o+= [[cx+sx*r*np.cos(a),sy*(hy-r)+sy*r*np.sin(a),z] for a in t]
    return o
#        z    back  front half-width corner
KEY=np.array([(-53,-45.5,30,32.6,11),(-66,-49,32,32.6,12),(-97,-54.5,40,32.6,13),(-140,-54,45,32.6,14),(-185,-50.5,47.5,32.6,13),
      (-212,-41.5,44,32.8,12),(-234,-30,30.5,28,11),(-249,-23.5,21.5,24.8,9),(-262,-20.6,18.2,23,8),(-274,-19.8,18.6,21.2,6),(-296,-19.8,19.4,19.2,4)],float)[::-1]
from scipy.interpolate import PchipInterpolator
_pc=PchipInterpolator(KEY[:,0],KEY[:,1:]);_z=np.linspace(-296,-53,50)
_v=ndi.gaussian_filter1d(_pc(_z),1.6,axis=0,mode='nearest');LOFT=[(z,*q) for z,q in zip(_z,_v)]
XB=lambda z:np.interp(z,_z,_v[:,0])
def hullpts(p): return mf.Manifold.hull_points(np.asarray(p,float))
def cyly(x,z,r,y0,y1,n=96): return rc.ycyl(x,z,r,y0,y1,n=n)
GX=np.array([[-45,62.3],[-60,61],[-97,58.5],[-142,54.5],[-160,53],[-180,50.5]])   # front of the shin guard, y=0
def build(verbose=True):
    src=rc.man(trimesh.load(HERE+'/shin_source/left_knee_link_ankle.stl'))
    drums=add(rc.drum(rc.F_AU),rc.drum(rc.F_AL))
    clean=src-(xb(21,80,-50,50,-330,-200)-rc.F_AL.cyl(rc.R_DRUM,-5,75))-(xb(4,80,-50,50,-330,-300)-cyly(0,-300,12.8,-50,50))-xb(15.5,80,-50,50,-330,-262)-(xb(11.5,80,-50,50,-283,-200)-rc.F_AL.cyl(rc.R_DRUM,-5,75))          # loose decorative bars at the front of the ankle
    clean=clean-xb(-60,60,-60,60,-340,-272)                      # the thin G1 ankle rings
    parts=sorted(clean.decompose(),key=lambda p:-p.volume());clean=parts[0]
    V=np.asarray(tm(src).vertices)
    g=V[(V[:,0]>41)&(V[:,2]>-176)&(V[:,2]<14)&(np.abs(V[:,1])<34)];g=g+np.c_[np.full(len(g),1.3),np.zeros((len(g),2))]
    d=[[2.9+47*np.cos(a),y,z0+47*np.sin(a)] for z0 in(rc.ANK_UP,rc.ANK_LO) for a in np.linspace(0,2*np.pi,72) for y in(-33.9,33.9)]
    spine=hullpts(np.r_[g,d])
    loft=[hullpts(slice_pts(*a)+slice_pts(*b)) for a,b in zip(LOFT[:-1],LOFT[1:])]
    w=V[(V[:,0]>46)&(V[:,1]>6)&(V[:,2]>-66)&(V[:,2]<10)]-[.6,.3,0]
    web=hullpts(np.r_[w,[[x,y,z] for x in(20,38) for y in(16,34) for z in(-66,-2)]])
    # raised yoke on the outside: teardrop from the knee to the rim of the upper ankle motor
    yk=lambda o:mf.Manifold.hull(add(cyly(0,0,39-o,28,34.5),cyly(0,0,33.5-o,28,42-o),cyly(2.9,-46,41-o,28,34.5),cyly(2.9,-46,35.5-o,28,42-o)))
    yoke=yk(0)
    f=smax(S(spine),S(add(*loft)),6)
    f=smax(f,S(web),2.5)
    top=np.interp(XX,[30,43,50,56],[-14,-9,-7,1]);f=smin(f,(top-ZZ)*.8,3)      # leave the crisp top edge of the shin guard alone
    f=smax(f,np.minimum(S(clean)-.3,np.minimum(ZZ+50,44-XX)),5)
    rings=add(*ankle.rings()).translate([0,0,ANK]);f=smax(f,S(rings)-.4,5)
    f=ndi.gaussian_filter(f,1.0)
    f=np.maximum(f,ndi.gaussian_filter(smax(f,S(yk(.5)),6),.7))
    K=np.load(HERE+'/shin_source/clearance.npz')
    f=smin(f,-ndi.gaussian_filter(resample(K['thigh'].astype(np.float32)),.8)-1.1,3)
    f=smin(f,ndi.gaussian_filter(resample(K['foot'].astype(np.float32)),2.2)-2.3,6)
    rk=np.hypot(XX,ZZ)-(50.3+12*np.clip((ZZ+32)/32,0,1.3));f=np.where((YY<17)&(ZZ>-49),smin(f,np.where(YY<15.4,rk,rk+3*(YY-15.4)),3),f)
    def mc(f):
        f=np.pad(f,2,constant_values=-5);v,t,_,_=measure.marching_cubes(f,0.0);v=(v-2)*H+LO
        R=mf.Manifold(mf.Mesh(v.astype(np.float32),t[:,::-1].astype(np.uint32)))
        return R if R.volume()>0 else mf.Manifold(mf.Mesh(v.astype(np.float32),t.astype(np.uint32)))
    R=mc(f);inner=mc(f-1.3)
    if verbose:print('field mesh',R.status(),round(R.volume()/1000),'cm3','')
    body=add(clean-xb(41,90,-60,60,-200,-14),R,drums,yoke,rings)
    # cable duct behind the shin guard, open at the top, one slot each side between the motors
    duct=[]
    for (z0,x0),(z1,x1) in zip(GX[:-2],GX[1:-1]):
        duct.append(hullpts([[x+o,y,z] for z,x in((z0+(6 if z0==-45 else .01),x0),(z1,x1)) for o in(-7.8,-3.4) for y in(-13,13)]))
    duct+=[xb(46.9,51.2,-60,60,-149,-137)]
    cut=[rc.pocket(rc.F_AU,90),rc.pocket(rc.F_AL,90),rc.child(rc.F_KCH,0,through=40),rc.F_AU.cyl(47,70,95),rc.F_AL.cyl(47,70,95),rc.F_AU.cyl(rc.R_DRUM+1.2,-40,1),rc.F_AL.cyl(rc.R_DRUM+1.2,-40,1),*duct,
         cyly(0,0,26.5,32.5,60)]
    # panel lines, 1.8 mm wide and 1.3 mm deep, on the calf and the front
    def rr(x,hw,z0,z1,r,hw1=None): 
        hw1=hw1 or hw;return mf.Manifold.hull(add(*[rc.Fr([x,y,z],[1,0,0],[0,1,0]).cyl(r,0,60,n=64) for y,z in((-hw+r,z1-r),(hw-r,z1-r),(-hw1+r,z0+r),(hw1-r,z0+r))]))
    lines=add(rr(-80,20.5,-206,-76,9)-rr(-80,18.7,-204.2,-77.8,7.2),(rr(20,19,-200,-28,8,13)-rr(20,17.2,-198.2,-29.8,6.2,11.2))^hullpts([[x,y,z] for z,x0 in((0,61),(-45,58),(-210,43)) for x in(x0,95) for y in(-40,40)]))
    cut.append(lines-inner)
    # room for the upper ankle crank (swings 45 deg up, 70 deg down)
    c=mf.Manifold.hull(add(cyly(2.9,-97.2,27,35.2,60),*[cyly(2.9-46*np.cos(np.radians(a)),-97.2+46*np.sin(np.radians(a)),10,35.2,60,48) for a in range(-75,47,10)]))
    cut.append(c)
    knee=rc.Fr([0,0,0],[0,1,0],[1,0,0]).cyl(50.0,-80,15.39)
    slot=xb(-60,60,-ankle.LUG_IN,ankle.LUG_IN,-345,ANK+1)         # the cross sits between the rings
    out=body-add(knee,*cut,slot,*[c.translate([0,0,ANK]) for c in ankle.ring_cuts()])
    return out
if __name__=='__main__':
    os.makedirs(OUT,exist_ok=True);L=build().simplify(.02);L=max(L.decompose(),key=lambda p:p.volume())
    for side,M in(('left',L),('right',L.mirror([0,1,0]))):
        t=tm(M);t=trimesh.Trimesh(t.vertices,t.faces,process=True);t.export(f'{OUT}/{side}_knee_link_ankle.stl')
        print(side,'watertight',t.is_watertight,t.extents.round(1),round(t.volume/1000),'cm3')
    if len(sys.argv)>2:                    # the shin without ankle motors gets the same ankle
        for side in('left','right'):
            p=rc.man(trimesh.load(f'{sys.argv[2]}/{side}_knee_link_integrated.stl'))-add(xb(21.5,90,-60,60,-340,-236),xb(-60,90,-60,60,-340,-262))
            low=(L if side=='left' else L.mirror([0,1,0]))^xb(-80,80,-60,60,-340,-238)
            M=max(add(p,low).decompose(),key=lambda q:q.volume());t=tm(M);t=trimesh.Trimesh(t.vertices,t.faces,process=True)
            t.export(f'{OUT}/{side}_knee_link_integrated.stl');print(side,'plain shin watertight',t.is_watertight,t.extents.round(1),round(t.volume/1000),'cm3')
