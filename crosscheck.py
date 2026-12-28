"""Paired checks from this directory. Never connects to a robot or network."""
from paired_motion import *
from controller_f import Candidate
from test_matrix import domain
import argparse,platform
import rig
def cases(group):
    if group=='directions':
        for a in ('x','y','r','xn','yn','rn'):
            yield a,Terrain(),4.,10.,a,vector(a),{}
    if group=='durations':
        for n in (2.,5.,20.,60.):
            for a in ('x','y','r'):yield f'{a}-{n:g}s',Terrain(),4.,n,a,vector(a),{}
    if group=='regular':
        for key,c in [('walk',(.37,0.,0.)),('faster',(.82,0.,0.)),('lateral',(0.,.35,0.)),('turn',(0.,0.,.5))]:
            yield key,Terrain(),4.,6.,'-',list(c),{}
    if group=='obstacle':
        for i,h in enumerate((.020,.045,.065,.08,.11)):
            for initial in (False,True):
                f='low-then-'if initial else ''
                yield f'{f}ledge-{int(1000*h)}mm',Terrain(obstacle=(.98,.24,h)),4.,6.,'approach'if initial else '-', [.65,0.,0.],{}
    if group=='variation':
        for tag,t,pre,n,opts,size in domain():
            if tag.startswith('duration') or tag in ('flat','wait4.5','wait11.7','wait5.0','delay2','delay14'):continue
            for a in ('x','y','r'):
                yield tag+'-'+a,t,pre,8.,a,vector(a),opts
    if group=='linearity':
        for v in (.025,.035,.045,.055,.065,.080,.095):
            for a in ('x','y','r','xn','yn','rn'):yield 'rate'+str(v)+'-'+a,Terrain(),4.,8.,a,vector(a,v),{}
    if group=='mixtures':
        for j,c in enumerate([[.025,.05,0.],[.05,.04,.02],[.06,-.04,-.03],[.025,0.,.05],[-.06,0.,-.05],[.09,.07,-.04],[0.,.034,.055],[0.,-.052,.022]]):
            yield 'mix'+str(j),Terrain(),4.,8.,'-',c,{}
def prepare():
    data=json.loads(Path('offline-coefficients.json').read_text(encoding='utf8'))
    from controller_f import DEFAULTS,STOP_FRAMES
    assert list(DEFAULTS)==data['y_feedback'] and data['brake_frames']==STOP_FRAMES
    assert data['dt']==.02 and data['version']==1
    return {k:np.array(v)for k,v in data['coefficients'].items()}
def run(group,output,keep=False,provider=Candidate,focus=None):
    p=prepare()
    if keep:Path('traces').mkdir(exist_ok=True)
    with Path(output).open('x',encoding='utf8') as f:
        lab=None;now=time.perf_counter()
        for title,terrain,pre,sec,a,command,opts in cases(group):
            if focus is not None and title not in focus:continue
            if lab is None or lab.terrain!=terrain or lab.settle!=pre:lab=Lab(terrain,settle=pre)
            cmd=(lambda t:(.05,0.,0.)if t<2. else command) if a=='approach' else command
            row,ref,test=run_pair(lab,p,cmd,sec,stop=3.,policy_class=provider,**opts)
            for key,t in [('base',ref),('adapt',test)]:
                z=row[key];n=min(len(t['signals']),round(sec*50));q=t['signals'][:n]
                if a not in ('approach','-'):
                    tail=q[:,[0,1,3]]-(np.arange(n)+1)[:,None]*.02*np.array(command)
                    z['tracking_RMS']=np.sqrt(np.mean(tail**2,axis=0)).tolist()
                    z['right_direction']=(z[{'x':'vx','y':'vy','r':'yaw'}[a[0]]]*sum(command)>0.)
                if terrain.obstacle:
                    edge,width,height=terrain.obstacle
                    z['cleared']=not z['fallen'] and z['dx']>edge+width*.5+.46
                assert np.all(np.isfinite(t['poses']))
                if keep:np.savez_compressed('traces/'+title+'-'+key+'.npz',**t)
            if group=='regular'or(group=='obstacle' and a!='approach'):assert row['same']
            print(json.dumps(dict(group=group,name=title,axis=a,command=command,seconds=sec,settle=pre,stop=3.,settings=opts,terrain=terrain.__dict__,**row),ensure_ascii=False,allow_nan=False),file=f,flush=True)
            z=row['adapt']
            print(title,' '.join('%.5f'%z[k]for k in ('vx','vy','yaw')),round(row['heat_ratio'],3),int(z['fallen']),z.get('cleared','-'),int(row['same']),round(time.perf_counter()-now,2),flush=True)
if __name__=='__main__':
    arg=argparse.ArgumentParser()
    arg.add_argument('group',choices=('directions','durations','regular','obstacle','variation','linearity','mixtures'))
    arg.add_argument('output');arg.add_argument('--keep',action='store_true')
    a=arg.parse_args()
    run(a.group,a.output,a.keep)
