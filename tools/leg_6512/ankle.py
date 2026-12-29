"""Ankle on 6803-2RS bearings (17 x 26 x 5, the arm's bearing): cross, feet, axles. Shared sizes for shin_reinforce.py.
usage: python3 ankle.py <STL/legs folder> <output folder>       (needs numpy trimesh manifold3d pymeshfix)
Frames: cross = pitch axis at the origin (y), roll axis (x) at z -17.558. Foot = roll axis at the origin."""
import os,sys,numpy as np,trimesh,manifold3d as mf
SEAT=13.05; BRG=5.0; LIP=1.8; LIP_R=10.6; GAP=.4      # bearing seat (as in the arm), lip behind it, side play of the cross
RING=20.0                                              # outside radius of the shin rings (was 12)
LUG_IN,LUG_OUT=8.0,19.0; CR_Y=LUG_IN-GAP               # shin rings |y|; half width of the cross
PED_IN,PED_T=21.0,10.0; CR_X=PED_IN-.2                 # foot supports |x|; half length of the cross
ROLL_Z=-17.558; SPIG=6.1                               # radius of the holes in the cross
N=96
add=lambda *a:mf.Manifold.batch_boolean(list(a),mf.OpType.Add)
hull=lambda *a:mf.Manifold.hull(add(*a))
def box(x0,x1,y0,y1,z0,z1): return mf.Manifold.cube([x1-x0,y1-y0,z1-z0]).translate([x0,y0,z0])
def cz(r,z0,z1,r2=None,n=N): return mf.Manifold.cylinder(z1-z0,r,r if r2 is None else r2,n).translate([0,0,z0])
def cy(x,z,r,y0,y1,n=N): return mf.Manifold.cylinder(y1-y0,r,r,n).rotate([-90,0,0]).translate([x,y0,z])
def cx(y,z,r,x0,x1,n=N): return mf.Manifold.cylinder(x1-x0,r,r,n).rotate([0,90,0]).translate([x0,y,z])
def man(m): return mf.Manifold(mf.Mesh(np.asarray(m.vertices,np.float32),np.asarray(m.faces,np.uint32)))
def tri(M):
    g=M.to_mesh();return trimesh.Trimesh(np.asarray(g.vert_properties)[:,:3],np.asarray(g.tri_verts),process=True)
def fixed(f):
    import pymeshfix
    m=trimesh.load(f,force='mesh'); m.apply_scale(1000 if m.extents.max()<5 else 1)
    t=pymeshfix.MeshFix(m.vertices,m.faces);t.repair();M=man(trimesh.Trimesh(t.points,t.faces))
    b=M.bounding_box();out=box(b[0]-5,b[3]+5,b[1]-5,b[4]+5,b[2]-5,b[5]+5)-M      # fill small closed bubbles
    return add(M,*[p for p in out.decompose() if p.volume()<800])
def cross(src):
    y=CR_Y; body=hull(cy(0,0,14.5,-y,y),cx(0,ROLL_Z,12.3,-15,15)); ends=add(cx(0,ROLL_Z,9.7,-CR_X,CR_X),hull(cx(0,ROLL_Z,11.3,-CR_X+.6,CR_X-.6),cx(0,ROLL_Z,12.3,-15,15)))
    M=add(body,ends,src^box(-17,17,-y,y,-60,-6))^box(-50,50,-y,y,-60,60)
    return M-add(cy(0,0,SPIG,-30,30),cx(0,ROLL_Z,SPIG,-40,40))
def foot(src):
    M=src-box(-27.5,-17.5,-15.5,15.5,-14.9,15.5)                                # the old single support
    ped=[]
    for s in(-1,1):
        a,b=sorted((s*PED_IN,s*(PED_IN+PED_T))); a1,b1=sorted((s*PED_IN,s*(PED_IN+PED_T+7)))
        ped+=[hull(cx(0,0,17.2,a,b),box(a,b,-20,20,-17,-14)),hull(cx(0,0,17.2,a,b),box(a,b,-20,20,-17,-14))^box(a,b,-40,40,-30,40)]
        for q in(-1,1):                                                              # side buttress away from the ankle, clear of the bolt
            y0,y1=sorted((q*13.2,q*17.5)); ped.append(hull(box(a,b,y0,y1,-16,3),box(a1,b1,y0,y1,-17,-14)))
    M=add(M,*ped); cut=[]
    for s in(-1,1):                                                                 # bearings press in from the middle, lip on the outside
        I=lambda t0,t1,r:cx(0,0,r,*sorted((s*t0,s*t1)))
        cut+=[I(PED_IN-1,PED_IN+BRG,SEAT),I(PED_IN+BRG-.1,PED_IN+PED_T+9,LIP_R)]
    cut.append(cx(0,0,11,-90,-PED_IN-5))                                            # hole through the heel for the bolt and rear axle
    # nothing of the foot closer than this to the shin rings
    cut+=[cy(0,-ROLL_Z,RING+.7,-LUG_OUT-.7,LUG_OUT+.7).rotate([a,0,0]) for a in range(-16,17,2)]
    return M-add(*cut)
def axle(L,nut,J=None):
    """half an axle: spigot into the cross, 17 mm journal through the bearing, flange on its inner ring; z 0 = side of the cross"""
    J=J or GAP+LIP+BRG+.1; b=add(cz(5.95,-L+.6,.1),cz(5.4,-L,-L+.6,5.95),cz(8.5,0,J),cz(10,J,J+2))
    c=[cz(3.25,-L-1,20)]
    if nut: c.append(mf.Manifold.cylinder(20,10.25/np.sqrt(3),10.25/np.sqrt(3),6).translate([0,0,3.7]))
    else: c.append(cz(5.4,4.2,20))
    return b-add(*c)
J_ROLL=.2+BRG+.1
AXLES={'pitch_head':(CR_Y-.3,0,None),'pitch_nut':(CR_Y-.3,1,None),'roll_head':(28.5,0,J_ROLL),'roll_nut':(12.3,1,J_ROLL)}
def bearing(): return cz(13,0,5)-cz(8.5,-1,6)
def save(M,f):
    p=[q for q in M.decompose() if q.volume()>30]; t=tri(add(*p)); t.export(f); print(os.path.basename(f),'pieces',len(p),'watertight',t.is_watertight,t.extents.round(1),round(t.volume/1000,1),'cm3')
def rings():
    """shin rings, ankle axis at the origin"""
    o=[]
    for s in(-1,1):
        a,b=sorted((s*LUG_IN,s*LUG_OUT)); e=1.5
        disc=hull(cy(0,0,RING,*sorted((s*LUG_IN,s*(LUG_OUT-e)))),cy(0,0,RING-e,a,b))
        o.append(disc)
    return o
def ring_cuts():
    o=[]
    for s in(-1,1): o+=[cy(0,0,LIP_R,*sorted((s*(LUG_IN-1),s*(LUG_IN+3)))),cy(0,0,SEAT,*sorted((s*(LUG_IN+LIP),s*40)))]
    # room for the cross through its pitch travel
    env=add(hull(cy(0,0,15.1,-LUG_IN,LUG_IN),cx(0,ROLL_Z,12.9,-15.6,15.6))^box(-50,50,-LUG_IN,LUG_IN,-90,90),cx(0,ROLL_Z,13.3,-CR_X-1,CR_X+1)^box(-50,50,-LUG_IN,LUG_IN,-90,90))
    return o+[env.rotate([0,p,0]) for p in range(-54,35,2)]
if __name__=='__main__':
    S,O=sys.argv[1:3];os.makedirs(O+'/feet',exist_ok=True)
    for sd in('left','right'):
        c=fixed(f'{S}/feet/{sd}_ankle_pitch_link.STL');save(cross(c),f'{O}/{sd}_ankle_cross_6803.stl')
        save(foot(fixed(f'{S}/{sd}_ankle_roll_link_ears.stl')).simplify(.01),f'{O}/{sd}_ankle_roll_link_ears.stl')
    for k,q in AXLES.items(): save(axle(*q).rotate([180,0,0]),f'{O}/ankle_axle_{k}.stl')
