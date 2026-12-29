"""Uniform axes for paired simulator comparisons. Every marker is a test."""
from pathlib import Path as P
import json,sys
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from turn_results import read_rows
def draw(output,scale=127):
    data=P(__file__).resolve().parent/'evidence'
    r=[s['metrics']for s in read_rows(data/'turns.jsonl.gz')if s['label']=='held']
    assert len(r)==96
    ink='#142F3E';green='#006F65';rust='#B4500C';muted='#4F6570'
    mpl.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,
          'axes.labelcolor':muted,'xtick.color':muted,'ytick.color':muted,'text.color':ink,
          'axes.edgecolor':'#B2C6CD','xtick.major.size':0,'ytick.major.size':0,'figure.facecolor':'white'})
    fig=plt.figure(figsize=(14.5,9.7))
    fig.text(.055,.95,'S10     /     MUJOCO                                 TURN RATE      +0.05 rad/s',size=11,weight='bold',color=green)
    fig.text(.945,.95,'96    /    PAIRED TESTS',ha='right',size=11,color=muted,weight='bold')
    fig.text(.055,.89,'More consistent turns, with some additional drift',fontsize=22.2,weight=700)
    fig.text(.055,.85,'One dot per simulated trial. The horizontal axis is the published profile, the vertical axis is the revised one. Dashed lines mark equality.',size=11.2,color=muted)
    specs=[('w2','Lowest average yaw rate over 2 s','rad/s',1,True),
           ('abs_yaw','Absolute rate error','rad/s',1,False),
           ('drift','Distance from start at turn end','cm',100,False),
           ('peak_tilt','Peak body tilt','rad',1,False)]
    for i,(key,title,unit,m,more)in enumerate(specs):
        row,col=divmod(i,2)
        left=.076+col*.482;bottom=.493-row*.365
        ax=fig.add_axes([left,bottom,.382,.243])
        x=np.array([a['published'][key]*m for a in r]);y=np.array([a['candidate'][key]*m for a in r])
        assert np.all(np.isfinite(x))and np.all(np.isfinite(y))
        a0=min(0.,min(x),min(y));b0=max(max(x),max(y));gap=(b0-a0)*.07
        lo=a0-gap;hi=b0+gap
        ax.set_xlim(lo,hi);ax.set_ylim(lo,hi)
        ax.set_axisbelow(True);ax.grid(color='#DBE5E8',linewidth=.6)
        ax.plot([lo,hi],[lo,hi],ls=(0,(4,3)),lw=1.15,c='#768A93')
        if more:
            ax.axvline(0,color=rust,lw=.8);ax.axhline(0,color=rust,lw=.8)
        mask=(y>x)if more else(y<x)
        for sel,color in ((~mask,rust),(mask,green)):
            ax.scatter(x[sel],y[sel],color=color,s=26,alpha=.76,linewidths=.36,edgecolors='white')
        ax.set_title(title,loc='left',weight=700,color=ink,pad=16,size=13.2)
        ax.set_title(unit,loc='right',color=muted,pad=16,size=10.5)
        ax.set_xlabel('Published');ax.set_ylabel('Revised')
        if more:note=f'Nonpositive    {sum(x<=0)} → {sum(y<=0)}'
        elif m==100:note=f'Mean     {np.mean(x):.2f} → {np.mean(y):.2f}'
        else:note=f'Mean     {np.mean(x):.5f} → {np.mean(y):.5f}'
        ax.text(1.,1.012,note,ha='right',va='bottom',weight=700,transform=ax.transAxes,color=green if sum(mask)>=48 else rust,fontsize=9.5)
    fig.text(.092,.044,'●  Improved',color=green,weight='bold',size=11)
    fig.text(.266,.044,'●  Equal or worse',color=rust,weight='bold',size=11)
    fig.text(.943,.044,'Independent closed-loop runs. No device or temperature measurements.',color=muted,size=10.6,ha='right')
    fig.savefig(output,dpi=int(scale),metadata={'Software':'Matplotlib'})
    plt.close(fig)
if __name__=='__main__':draw(*sys.argv[1:])
