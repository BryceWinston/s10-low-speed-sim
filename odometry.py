"""Approximate base velocity using only a 57-element simulated observation.
Test oracle and reports use MuJoCo poses; this estimator never sees them.
"""
from math import sin,cos,sqrt,exp
DIRECTION=(1.,-1.,1.,-1.)
FRONT=(1.,1.,-1.,-1.)
def kinematic(x):
    """Returns one no-slip velocity estimate per wheel in the base frame."""
    wx,wy,wz=4.*x[0],4.*x[1],4.*x[2];gx,gy,gz=map(float,x[3:6])
    rows=[]
    for j in range(4):
        f=FRONT[j];b=DIRECTION[j];a=j*3
        hx=float(x[9+a])+.05*b;hy=float(x[10+a])-.35*f;kn=float(x[11+a])+.65*f
        v0=float(x[25+a])*20;v1=float(x[26+a])*20;v2=float(x[27+a])*20;v3=float(x[37+j])*20
        c,s=cos(hx),sin(hx)
        # Cylinder axis is (0,c,-s). The offset points to its lowest rim.
        dot=gy*c-gz*s
        k=.081/sqrt(max(.000001,gx*gx+gy*gy+gz*gz-dot*dot))
        end=(.0185 if dot>=0 else -.0185)-dot*k
        dx,dy,dz=k*gx,k*gy+c*end,k*gz-s*end
        ax=.2277*f;ay=.0574*b
        bx=ax;by=ay+.0779*b*c;bz=-.0779*b*s
        tx=bx+.18*sin(hy);ty=by-.18*cos(hy)*s;tz=bz-.18*cos(hy)*c
        rx=tx+.18*sin(hy+kn)+dx
        ry=ty+.045891*b*c-.18*cos(hy+kn)*s+dy
        rz=tz-.045891*b*s-.18*cos(hy+kn)*c+dz
        # Local contact speed from base angular velocity and the four
        # nested joint rotations about their respective centres.
        vx=wy*rz-wz*ry
        vy=wz*rx-wx*rz+v0*rz
        vz=wx*ry-wy*rx-v0*(ry-ay)
        ex=v1*(rx-bx)+v2*(rx-tx)+v3*dx
        ey=v1*(ry-by)+v2*(ry-ty)+v3*dy
        ez=v1*(rz-bz)+v2*(rz-tz)+v3*dz
        vx-=c*ez+s*ey
        vy+=s*ex
        vz+=c*ex
        rows.append((gx*rx+gy*ry+gz*rz,-vx,-vy,-vz,rx,ry,rz))
    return rows
def estimate(x,mode=0):
    q=kinematic(x)
    height=max(v[0]for v in q)
    gx,gy,gz=map(float,x[3:6])
    if mode==0:weights=[max(0.,1.-(height-v[0])/.00075)for v in q]
    elif mode==1:weights=[exp((v[0]-height)*4200)for v in q]
    elif mode==2:weights=[1. if v[0]>=height-.001 else 0. for v in q]
    elif mode==3:weights=[max(0.,1.-(height-v[0])/.0003)for v in q]
    else:weights=[exp((v[0]-height)*1800)for v in q]
    total=sum(weights)
    u,v,w=[sum(y[i]*a for y,a in zip(q,weights))/total for i in range(1,4)]
    cp=sqrt(max(1.e-5,gy*gy+gz*gz));sp=gx
    sr=-gy/cp;cr=-gz/cp
    # Body tangent velocities expressed in the yaw-only frame.
    return (cp*u+sp*(sr*v+cr*w),cr*v-sr*w,4*(float(x[1])*sr+float(x[2])*cr)/cp)
if __name__=='__main__':
    from paired_motion import *
    from motion_adapter import Controller
    import sys
    p=read_coefficients(sys.argv[1]+'.json')
    for name,tr in [('flat',Terrain()),('ice',Terrain(friction=.72)),('grip',Terrain(friction=1.22)),('heavy',Terrain(load=2.3)),('sym',Terrain(inertia_offset=0.))]:
        l=Lab(tr)
        for a in ('x','y','yn','r','rn'):
            z,t=l.test(vector(a),seconds=6.,control=Controller(l.net,p),trace=True)
            n=len(t['poses'])
            skip=50
            end=t['signals'][:,[0,1,3]]
            dt=end[skip:]-end[skip-1:-1];pose=end[skip-1:-1,2]+z['initial_yaw']
            c,s=np.cos(pose),np.sin(pose);x,y=dt[:,0].copy(),dt[:,1].copy()
            # end was rotated to the initial frame.
            c,s=np.cos(pose-z['initial_yaw']),np.sin(pose-z['initial_yaw'])
            dt[:,0],dt[:,1]=c*x+s*y,-s*x+c*y
            act=dt.mean(axis=0)/.02
            out=[]
            for mode in range(5):
                est=np.array([estimate(x,mode) for x in t['obs'][skip:]])
                out.append(est.mean(axis=0)-act)
            print(name,a,*[int(round(v*1000)) for v in act],'err',';'.join('/'.join(str(round(x*1000))for x in err)for err in out),flush=True)
