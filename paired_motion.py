"""Record original and modified paired S10 dynamics under identical conditions."""
import os,time,json,math,sys
from pathlib import Path
import numpy as np
from rig import Lab,Terrain,session,ZERO
from sandbox_motion import footstats
from motion_adapter import Controller,read_coefficients
def vector(tag,s=.05):
    axis='xyr'.find(tag[0]);z=np.zeros(3)
    assert axis>=0
    z[axis]=-s if tag.endswith('n') else s
    return z.tolist()
def run_pair(lab,params,c,seconds,stop=2.,policy_class=Controller,**opts):
    ctrl=policy_class(lab.net,params)
    b,t0=lab.test(c,seconds,stop=stop,trace=True,**opts)
    m,t1=lab.test(c,seconds,control=ctrl,stop=stop,trace=True,**opts)
    assert np.array_equal(t0['obs'][0],t1['obs'][0])
    for s,t in [(m,t1),(b,t0)]:
        count=round(seconds*50)
        s.update(footstats(lab,dict(poses=t['poses'][:count])))
        s['joint_heat']=list(np.mean(t['torque'][:count*20]**2,axis=0))
        s['body_yaw_rms']=float(np.sqrt(np.mean(t['signals'][:count,11]**2)))
        s['mean_thermal_including_stop']=float(np.mean(np.sum(t['torque']**2,axis=1)))
        for j,tick in enumerate((1,2,3,5,7,10,15,20,30,60)):
            if seconds<tick or count>len(t['poses']):break
            s['after_'+str(tick)+'s']=t['signals'][tick*50-1,[0,1,3]].tolist()
    result=dict(base=b,adapt=m,heat_ratio=m['heat_proxy']/b['heat_proxy'],switches=ctrl.changes,same=np.array_equal(t0['poses'],t1['poses']))
    return result,t0,t1
def main_test(coeff,tag,secs=10):
    lab=Lab();params=read_coefficients(coeff+'.json')
    with Path(tag+'.jsonl').open('x')as f:
        for axis in ('x','y','r','xn','yn','rn'):
            c=vector(axis)
            row,t0,t1=run_pair(lab,params,c,secs,3.)
            base=row['base'];prop=row['adapt']
            print(axis,'original',np.round([base['vx'],base['vy'],base['yaw']],5),'new',np.round([prop['vx'],prop['vy'],prop['yaw']],5),'torque2',round(row['heat_ratio'],3),'exit',round(prop['stop_speed'],4),'max tilt',round(prop['peak_tilt'],3),'fallen',prop['fallen'],flush=True)
            print(json.dumps(dict(axis=axis,cmd=c,seconds=secs,**row)),file=f,flush=True)
if __name__=='__main__':main_test(sys.argv[1],sys.argv[2],float(sys.argv[3])if len(sys.argv)>3 else 10)
