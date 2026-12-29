"""Re-cut the OpenG1 leg links for the Berkeley 6512 actuator (MAD M6C12).
usage: python3 recut.py <STL/legs folder of the 5010 version> <output folder>"""
import sys,os,numpy as np,trimesh,manifold3d as mf
SRC,OUT=sys.argv[1],sys.argv[2]; os.makedirs(OUT,exist_ok=True)
N=128
# ---- 6512 actuator (from Berkeley's meshes). t = 0 at the output face, + towards the motor
R_HOUS=44.0; L_UNIT=66.0; R_POCK=44.2; FLOOR=4.0; WALL=3.2; R_DRUM=R_POCK+WALL
R_MOUNT=40.0            # 8 captive M3 nuts in the back of Berkeley's motor shell
R_OUT=20.0              # 6 M3 inserts in the output shaft
HIP_OUT=6.0             # each leg moves out by this much
WAIST_Z=16.0            # waist output face (was 2.2)
ANK_UP,ANK_LO=-97.2,-188.7   # ankle actuator heights below the knee (were -60.1, -135.1)
def man(m): return mf.Manifold(mf.Mesh(np.asarray(m.vertices,np.float32),np.asarray(m.faces,np.uint32)))
def load(f,mirror=False,scale=1):
    m=trimesh.load(os.path.join(SRC,f),force='mesh'); M=man(m); assert not M.is_empty() and M.volume()>0,(f,M.status())
    return M.mirror([0,1,0]) if mirror else M
def save(M,f,mirror=False):
    if mirror:M=M.mirror([0,1,0])
    M=M.simplify(0.005) if hasattr(M,'simplify') else M
    parts=sorted(M.decompose(),key=lambda p:-p.volume()); keep=[p for p in parts if p.volume()>50]
    dropped=[round(p.volume(),1) for p in parts if p.volume()<=50]
    M=mf.Manifold.batch_boolean(keep,mf.OpType.Add)
    g=M.to_mesh(); t=trimesh.Trimesh(np.asarray(g.vert_properties)[:,:3],np.asarray(g.tri_verts),process=True)
    os.makedirs(os.path.dirname(os.path.join(OUT,f)) or '.',exist_ok=True); t.export(os.path.join(OUT,f))
    print(f'{f:48s} bodies {len(keep)} {[round(p.volume()/1000,1) for p in keep]} dropped {dropped} watertight {t.is_watertight} size {np.round(t.extents,1)} vol {t.volume/1000:.0f}cm3')
    return t
class Fr:
    def __init__(s,o,t,u):
        t=np.array(t,float);t/=np.linalg.norm(t);u=np.array(u,float);u-=t*(u@t);u/=np.linalg.norm(u);v=np.cross(t,u)
        s.M=np.c_[u,v,t,np.array(o,float)]
    def put(s,M): return M.transform(s.M)
    def cyl(s,r,t0,t1,u=0,v=0,r2=None,n=N): return s.put(mf.Manifold.cylinder(t1-t0,r,r if r2 is None else r2,n).translate([u,v,t0]))
    def box(s,u0,u1,v0,v1,t0,t1): return s.put(mf.Manifold.cube([u1-u0,v1-v0,t1-t0]).translate([u0,v0,t0]))
def add(*a): return mf.Manifold.batch_boolean([x for x in a if x is not None],mf.OpType.Add)
def pol(r,a): a=np.radians(a);return r*np.cos(a),r*np.sin(a)
def mount_angles(gap): return [gap+s*33.75+90*k for k in range(4) for s in(-1,1)]   # gap = direction left free for wires
def drum(F,floor=FLOOR,front=1.0,r=R_DRUM,ch=2.0):
    e=L_UNIT+floor
    return add(F.cyl(r-1,front,front+1,r2=r),F.cyl(r,front+1,e-ch),F.cyl(r,e-ch,e,r2=r-ch))
def pocket(F,gap,floor=FLOOR,mouth=6,csk=True,use=None,centre=33.0,tunnel=None):
    e=L_UNIT+floor
    c=[F.cyl(R_POCK,-0.01,L_UNIT),F.cyl(R_POCK+0.8,0.99,1.8,r2=R_POCK),F.cyl(R_DRUM+1.2,-mouth,1.0),F.cyl(centre,L_UNIT-.01,e+.01 if tunnel is None else e)]
    for a in (mount_angles(gap) if use is None else use):
        u,v=pol(R_MOUNT,a); c.append(F.cyl(1.7,L_UNIT-.1,e+.1,u,v,n=32))
        if tunnel: c.append(F.cyl(3.3,e,e+tunnel,u,v,n=32))
        elif csk: c.append(F.cyl(1.7,e-1.7,e+.01,u,v,r2=3.3,n=32)); c.append(F.cyl(3.3,e,e+3,u,v,n=32))
    return add(*c)
def child(F,phase,through=60,head=3.25,plate=3.2,relief=49.6,step=1.5,boss=27.0):
    """bolt pattern for the 6512 output. The child is on the -t side."""
    c=[F.cyl(7.0,-2,.1),F.cyl(boss,-.0,20)]
    if relief: c.append(F.cyl(relief,-step,20)-F.cyl(boss,-step-1,.0))
    for k in range(6):
        u,v=pol(R_OUT,phase+60*k); c+= [F.cyl(1.7,-plate-.1,.1,u,v,n=32),F.cyl(head,-through,-plate,u,v,n=32)]
        u,v=pol(R_OUT,phase+30+60*k); c.append(F.cyl(3.5,-.8,.1,u,v,n=32))
    return add(*c)
s,co=0.174010,0.984744
J_ROLL=np.array([[co,0,-s,0],[0,1,0,52],[s,0,co,-30.465]])
J_KNEE=np.array([[co,0,s,-78.273],[0,1,0,2.1489],[-s,0,co,-177.34]])
def inv34(M):
    A=np.eye(4);A[:3]=M;return np.linalg.inv(A)[:3]
def rollpt(p): return J_ROLL[:,:3]@np.array(p,float)+J_ROLL[:,3]
F_PITCH=Fr([0,64.452+HIP_OUT,-102.7],[0,-1,0],[1,0,0])          # in pelvis
F_WAIST=Fr([0,0,WAIST_Z],[0,0,-1],[1,0,0])                      # in pelvis
F_PCH=Fr([0,0,0],[0,-1,0],[1,0,0])                              # child side of hip pitch, pitch link
F_ROLL=Fr(rollpt([33.5,0,0]),J_ROLL[:,:3]@[-1,0,0],[0,1,0])     # in pitch link
F_RCH=Fr([33.5,0,0],[-1,0,0],[0,1,0])                           # child side, roll link
F_YAW=Fr([25.001,0,-124.12],[0,0,1],[1,0,0])                    # in roll link
F_YCH=Fr([0,0,0],[0,0,1],[1,0,0])                               # child side, thigh
F_KNEE=Fr([-78.273,17.5,-177.34],[0,-1,0],[1,0,0])              # in thigh
F_KCH=Fr([0,15.4,0],[0,-1,0],[1,0,0])                           # child side, shin
F_AU=Fr([2.9,36,ANK_UP],[0,-1,0],[1,0,0]); F_AL=Fr([2.9,-36,ANK_LO],[0,1,0],[1,0,0])
BIG=mf.Manifold.cube([800,800,800],True)
def half(y0): return mf.Manifold.cube([800,400,800]).translate([-400,y0,-400])
def ycyl(x,z,r,y0,y1,r2=None,n=48): return Fr([x,0,z],[0,1,0],[1,0,0]).cyl(r,y0,y1,r2=r2,n=n)
def xb(x0,x1,y0,y1,z0,z1): return mf.Manifold.cube([x1-x0,y1-y0,z1-z0]).translate([x0,y0,z0])
def ear(x,z,y1=9.0,w=6.5,d=1):   # rounded lug, bolt along y
    return ycyl(x,z,w,0,y1)

def pelvis(side):
    m=load(f'pelvis_{side}_half_waist.stl',side=='right'); fl=64.452+HIP_OUT-L_UNIT      # floor of the hip pocket, down to the split plane
    m=m^half(0)
    d=drum(F_PITCH,fl,ch=.01)
    ears=[(53,2),(53,-36),(-53,2),(-53,-36)]
    pads=[]
    for x,z in ears:
        sg=np.sign(x); pads.append(mf.Manifold.hull(add(ear(x,z),xb(min(sg*45.2,sg*46),max(sg*45.2,sg*46),0,12,z-9,z+9))))
    pads.append(mf.Manifold.hull(add(ear(0,-157),xb(-11,11,0,9,-150,-148.5))))
    body=add(m,d,drum(F_WAIST,FLOOR,ch=.01)^half(0),*pads)
    body=add(body,xb(-47.5,47.5,0,12,-100,-52),ycyl(38,-80,3,0,14),ycyl(41,-52,3,0,14),ycyl(-41,-52,3,0,14))                      # old joints that no longer line up
    ws=[45+90*k for k in range(4)]+[22.5+90*k for k in range(4)]   # waist: M3 inserts, screwed from above
    cut=[pocket(F_PITCH,180,fl),pocket(F_WAIST,0,FLOOR,use=[]),*[F_WAIST.cyl(2.0,L_UNIT-.1,L_UNIT+8,*pol(R_MOUNT,a),n=32) for a in ws],
         xb(-70,-30,-1,fl,-102.7-8,-102.7+8),                               # hip pitch motor + encoder wires out of the back
         xb(-70,-25,-8,8,WAIST_Z-L_UNIT-FLOOR,WAIST_Z-L_UNIT+.01)]            # waist motor + encoder wires out of the back
    bolts=ears+[(0,-157),(38,-62),(-38,-62)]
    for x,z in bolts:
        if side=='left': cut.append(ycyl(x,z,2.0,-1,8 if (x,z) in ears+[(0,-157)] else 9))
        else:
            e=(x,z) in ears+[(0,-157)]
            cut.append(ycyl(x,z,1.7,-1,10)); cut.append(ycyl(x,z,3.25,5.8 if e else 4.5,20 if e else 80))   # screw head + driver
    for x in(-41.5,41.5): cut.append(ycyl(x,-72,2.05,-1,10))
    return save(body-add(*cut),f'pelvis_{side}_half_waist.stl',side=='right')
def pitch(side):
    m=load(f'{side}_hip_pitch_link_integrated.stl',side=='right')
    body=add(m,F_PCH.cyl(23,-20,0),drum(F_ROLL))
    old=add(*[ycyl(*pol(18,a),3.45,40,110) for a in(-130,-70,-10,50,110,170)])^m.hull()
    body=add(body,old)^half(0)
    return save(body-add(pocket(F_ROLL,90),child(F_PCH,30,through=130)),f'{side}_hip_pitch_link_integrated.stl',side=='right')
def roll(side):
    m=load(f'{side}_hip_roll_link_integrated_yaw.stl',side=='right')
    h=m.hull()
    body=add(m,F_RCH.cyl(22.4,-70,0)^h,drum(F_YAW))
    cut=[pocket(F_YAW,180+45-11.25+0,use=[101.25,78.75,168.75,191.25,258.75,281.25])]
    for a in(78.75,281.25): u,v=pol(R_MOUNT,a); cut.append(F_YAW.cyl(3.3,L_UNIT+FLOOR,L_UNIT+60,u,v))
    J=np.array([[1,0,0,0],[0,1,0,64.452+HIP_OUT],[0,0,1,-102.7]]); p=F_PITCH.cyl(R_DRUM+1,.5,60).transform(inv34(J)).transform(inv34(J_ROLL))
    cut+=[p.rotate([-a,0,0]) for a in range(-32,-9,2)]
    cut+=[child(F_RCH,30,through=90)]
    return save(body-add(*cut),f'{side}_hip_roll_link_integrated_yaw.stl',side=='right')
def thigh(side):
    m=load(f'{side}_hip_yaw_link_knee_integrated_yaw.stl',side=='right')
    body=add(m,F_YCH.cyl(20,-9,0),drum(F_KNEE))
    fold=[F_AU.cyl(R_DRUM+0.8,-1,72).rotate([0,a,0]).transform(J_KNEE) for a in np.arange(140,161,1)]
    return save(body-add(*fold,pocket(F_KNEE,270),child(F_YCH,0,through=230,head=3.8,relief=52)),f'{side}_hip_yaw_link_knee_integrated_yaw.stl',side=='right')
def shin(side):
    m=load(f'{side}_knee_link_ankle.stl',side=='right')
    neck=Fr([2.9,0,-60.1],[0,1,0],[1,0,0]).cyl(38,15.4,35.0)
    core=add(xb(-70,41,-60,60,-200,-44),xb(-70,41,-60,15.4,-60,-15))      # the old, smaller ankle housings
    web=mf.Manifold.hull(add(F_AU.cyl(44,2,69),F_AL.cyl(44,2,69)))        # one smooth body between the two new ones
    body=add(m-core,F_KCH.cyl(23,-17.1,0),neck,web,drum(F_AU),drum(F_AL))
    knee=Fr([0,0,0],[0,1,0],[1,0,0]).cyl(50.0,-80,15.39)      # room for the knee housing on the thigh
    # the front shell just touched the thigh with the leg straight: sweep the thigh out of it
    t=load(f'{side}_hip_yaw_link_knee_integrated_yaw.stl',side=='right').transform(inv34(J_KNEE))
    knee=add(knee,*[t.rotate([0,-a,0]) for a in np.arange(-7,3.1,1)])
    return save(body-add(knee,pocket(F_AU,90),pocket(F_AL,90),child(F_KCH,0,through=40)),f'{side}_knee_link_ankle.stl',side=='right')
def shin_plain(side):      # shin without ankle motors: only the knee bolt pattern changes
    m=load(f'{side}_knee_link_integrated.stl',side=='right')
    parts=sorted(m.decompose(),key=lambda p:-p.volume())
    knee=Fr([0,0,0],[0,1,0],[1,0,0]).cyl(50.0,-80,15.39)
    t=load(f'{side}_hip_yaw_link_knee_integrated_yaw.stl',side=='right').transform(inv34(J_KNEE))
    knee=add(knee,*[t.rotate([0,-a,0]) for a in np.arange(-7,3.1,1)])
    return save(add(m,F_KCH.cyl(23,-17.1,0))-add(knee,child(F_KCH,0,through=40)),f'{side}_knee_link_integrated.stl',side=='right')
def waist():
    m=load('waist_yaw_link_integrated.stl')
    return save((add(m,mf.Manifold.cylinder(6,22.4,22.4,N).translate([0,0,WAIST_Z]),*[mf.Manifold.cylinder(57,3.4,3.4,32).translate([*pol(18,60*k),WAIST_Z]) for k in range(6)])^mf.Manifold.cube([400,400,400]).translate([-200,-200,WAIST_Z]))-child(Fr([0,0,WAIST_Z],[0,0,-1],[1,0,0]),0,through=100),'waist_yaw_link_integrated.stl')
def crank():
    m=load('ankle_crank.stl'); F=Fr([0,0,2],[0,0,-1],[1,0,0])
    b=add(m,mf.Manifold.cylinder(8,26,26,N).translate([0,0,2]))
    c=[F.cyl(6,-20,1)]
    for k in range(6):
        u,v=pol(R_OUT,60*k+30); c+=[F.cyl(1.7,-20,1,u,v,n=32),F.cyl(3.25,-20,-3.2,u,v,n=32)]
        u,v=pol(R_OUT,60*k); c.append(F.cyl(3.5,-.8,.1,u,v,n=32))
    keep=ycyl(0,0,0.1,0,.1)
    b=add(m,mf.Manifold.cylinder(8,26,26,N).translate([0,0,2])); 
    for k in range(6): b=add(b,mf.Manifold.cylinder(8,3.4,3.4,32).translate([*pol(18,60*k),2]))
    pin=mf.Manifold.cylinder(20,2.15,2.15,32).translate([-44,0,-4])
    return save(b-add(*c,pin),'ankle_crank.stl')
def fit():
    F=Fr([0,0,70],[0,0,-1],[1,0,0]); b=F.cyl(R_DRUM,56,70)-pocket(F,0); save(b,'fit_test_6512_pocket.stl')
    G=Fr([0,0,0],[0,0,1],[1,0,0]); save(G.cyl(27,-5,0)-child(G,0,relief=None),'fit_test_6512_output.stl')
if __name__=='__main__':
    for sd in('left','right'):
        for f in(pelvis,pitch,roll,thigh,shin,shin_plain): f(sd)
    waist();crank();fit()
