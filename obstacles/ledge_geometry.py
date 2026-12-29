"""Extra offline measures for MuJoCo traces. No control or inference calls.
Read world coordinates by forward kinematics from saved simulator poses.
"""
import math
import numpy as np
def check(lab,trace,seconds,fallen):
    import mujoco as mj
    model=lab.m
    block=model.geom('lab_ledge')
    start=float(block.pos[0]-block.size[0])
    finish=float(block.pos[0]+block.size[0])
    height=float(block.pos[2]+block.size[2])
    side=float(block.size[1])
    labels=('fl_wheel','fr_wheel','hl_wheel','hr_wheel')
    body=[model.body(name).id for name in labels]
    wheel=[]
    radius=[];half=[]
    for j in body:
        idx=[h for h in range(model.ngeom)
                 if model.geom_bodyid[h]==j and int(model.geom_type[h])==int(mj.mjtGeom.mjGEOM_CYLINDER)]
        assert len(idx)==1
        g=idx[0];wheel.append(g)
        assert abs(model.geom_pos[g]).max()<1.e-10
        radius.append(float(model.geom_size[g][0]));half.append(float(model.geom_size[g][1]))
    # Circumscribed sphere covers the cylinder for every wheel orientation.
    bound=np.hypot(radius,half)
    frames=trace['poses'];n=round(seconds*50)
    assert len(frames)>0
    scratch=mj.MjData(model)
    path=np.empty((len(frames),4,3))
    for k,q in enumerate(frames):
        scratch.qpos[:]=q
        mj.mj_kinematics(model,scratch)
        path[k]=scratch.xpos[body]
    assert np.isfinite(path).all()
    xx,yy,zz=path.transpose(2,0,1)
    on=(xx>=start)&(xx<=finish)
    floor=zz-height-np.array(radius)
    overshoot=float((np.abs(yy)+bound).max())
    begin=float(np.min(start-xx[0]-bound))
    during=max(0,min(len(frames),n)-1)
    gap=np.min(xx-finish-bound,axis=1)
    ending=float(np.min(gap[-25:]))
    coverage=[int(np.count_nonzero(m)) for m in on.T]
    reached=float(np.min(gap[during:]))
    cross=np.flatnonzero(gap>=0.)
    stable=bool(len(frames)>=n+25 and gap[during]>=0 and ending>=0)
    below=float(floor[on].min())if np.any(on)else None
    valid=bool(not fallen and begin>0. and overshoot<side and min(coverage)>0 and stable)
    # Signed height diagnostic only. Contact compliance and wheel tilt can
    # lower the centre relative to a vertical, rigid wheel.
    return dict(wheel_check=valid,initial_margin_m=begin,end_command_m=float(gap[during]),stop_tail_margin_m=ending,
                post_min_m=reached,nearest_side_margin_m=side-overshoot,centres_above=coverage,
                first_all_clear_s=(int(cross[0])+1)*.02 if len(cross) else None,lowest_crossing_offset_m=below)
def power(trace,seconds):
    # Torque squared is a load indicator only. No temperature model.
    tor=trace['torque'];vel=trace['velocity'];n=min(len(tor),round(seconds*1000))
    assert tor.ndim==vel.ndim==2 and tor.shape[1]==vel.shape[1]==16 and len(vel)*5==len(tor)
    assert np.isfinite(tor).all() and np.isfinite(vel).all()
    sq=tor*tor
    whole=np.mean(sq,axis=0)
    work=np.abs(tor[4::5]*vel).sum(axis=0)*.005
    out=dict(command=np.mean(sq[:n],axis=0).tolist(),with_stop=whole.tolist(),abs_work=work.tolist())
    cum=np.vstack((np.zeros((1,sq.shape[1])),np.cumsum(sq,axis=0)))
    for width in (100,1000):
        size=min(width,len(tor))
        peaks=np.max((cum[size:]-cum[:-size])/size,axis=0)
        out['peak_'+str(width)]=peaks.tolist()
    return out
