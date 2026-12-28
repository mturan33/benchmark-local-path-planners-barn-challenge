"""Draws Figures 3 to 8 of the paper from runs.csv and tests.json (after analyze.py). usage: python3 figs.py"""
import json,itertools,numpy as np,pandas as pd,matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':8.5,'axes.edgecolor':'#9c9c9c','axes.linewidth':.6,'axes.spines.top':False,'axes.spines.right':False,'text.color':'#191919','axes.labelcolor':'#191919','xtick.color':'#444','ytick.color':'#191919','savefig.dpi':300})
D=pd.read_csv('runs.csv'); R=json.load(open('tests.json'))
NAME={'dwa':'DWA','fastdwa':'FastDWA','dwa_default':'DWA-default','eband':'EBand','teb':'TEB','e2e':'E2E','lflh':'LfLH','applr':'APPLR'}
P=[a for a in ['teb','eband','dwa','dwa_default','fastdwa','e2e','lflh','applr'] if a in set(D.planner)]
COL=dict(teb='#257de0',eband='#f47230',dwa='#00b894',dwa_default='#f2a600',fastdwa='#ee7fac',e2e='#008a17',lflh='#6a4ce2',applr='#ec4647')
LEARN={'e2e','lflh','applr'}
# Fig 3 outcomes
fig,ax=plt.subplots(figsize=(6.3,.33*len(P)+.75))
for i,a in enumerate(P):
    d=D[D.planner==a]; x=0
    for k,c,tc in(('succeeded','#257de0','white'),('collided','#ec4647','white'),('timeout','#c9c9c9','#191919')):
        n=(d.out==k).sum(); ax.barh(i,n,left=x,color=c,height=.68,edgecolor='white',linewidth=1.4,label={'succeeded':'Goal reached','collided':'Collision','timeout':'Timeout (100 s)'}[k] if i==0 else None)
        if n>=8: ax.text(x+n/2,i,str(n),ha='center',va='center',color=tc,fontsize=8)
        x+=n
ax.set_yticks(range(len(P)),[NAME[a] for a in P]); ax.invert_yaxis(); ax.set_xlim(0,300); ax.set_xlabel('Number of maps (of 300)'); ax.spines['left'].set_visible(False); ax.tick_params(length=0)
ax.legend(ncol=3,loc='lower center',bbox_to_anchor=(.5,1.0),frameon=False,fontsize=8,handlelength=1.2)
fig.savefig('fig3.png',bbox_inches='tight'); plt.close()
# Fig 4 cumulative
fig,ax=plt.subplots(figsize=(6.3,3.1)); ends=[]
for a in P:
    t=np.sort(D[(D.planner==a)&(D.success==1)].time.dropna().values); n0=D[(D.planner==a)].success.sum(); y=np.arange(1,len(t)+1)/300*100
    ax.step(np.r_[0,t,100],np.r_[0,y,y[-1]],where='post',color=COL[a],lw=1.8,ls='--' if a in LEARN else '-'); ends.append([y[-1],a])
ends.sort(); c=np.mean([e[0] for e in ends]); pos=[c+4.8*(i-(len(ends)-1)/2) for i in range(len(ends))]
over=0
for (y,a),p in zip(ends,pos):
    ax.plot([100,101.5],[y,p],color='#9c9c9c',lw=.5,clip_on=False); ax.text(102,p,NAME[a],va='center',fontsize=8)
ax.set_xlim(0,100); ax.set_ylim(0,100); ax.set_xlabel('Time since the start of the run (s)'); ax.set_ylabel('Maps solved (% of all 300)'); ax.grid(color='#e9e9e9',lw=.6); ax.set_axisbelow(True)
from matplotlib.lines import Line2D
ax.legend([Line2D([],[],color='#555',lw=1.6),Line2D([],[],color='#555',lw=1.6,ls='--')],['Classical','Learning-based'],frameon=False,loc='lower right',fontsize=8)
fig.savefig('fig4.png',bbox_inches='tight'); plt.close()
# p-value matrices
def pm(ax,key,title,shown):
    n=len(P)
    for i in range(n):
        for j in range(n):
            if j>=i: continue
            a,b=P[j],P[i]; r=R[key][f'{a}|{b}']; p=r['p']; c='#1c5fae' if p<.001 else '#5b9be6' if p<.01 else '#bcd7f6' if p<.05 else '#f0f0f0'
            ax.add_patch(Rectangle((j-.48,i-.48),.96,.96,color=c)); s='<0.001' if p<.001 else f'{p:.3f}' if p<.9995 else '1.000'
            ax.text(j,i-(.13 if shown else 0),s,ha='center',va='center',fontsize=6.6,color='white' if p<.001 else '#191919')
            if shown: ax.text(j,i+.24,f"n={r['n']}",ha='center',va='center',fontsize=5.6,color='white' if p<.001 else '#444')
    ax.set_xlim(-.5,n-1.5); ax.set_ylim(n-.5,.5); ax.set_xticks(range(n-1),[NAME[a] for a in P[:-1]],rotation=40,ha='right'); ax.set_yticks(range(1,n),[NAME[a] for a in P[1:]])
    ax.set_title(title,fontsize=9); ax.tick_params(length=0); [s.set_visible(False) for s in ax.spines.values()]
def two(fn,k1,t1,k2,t2,shown):
    fig,ax=plt.subplots(1,2,figsize=(7.0,3.0)); pm(ax[0],k1,t1,shown); pm(ax[1],k2,t2,shown)
    h=[Rectangle((0,0),1,1,color=c) for c in('#1c5fae','#5b9be6','#bcd7f6','#f0f0f0')]
    fig.legend(h,['p < 0.001','p < 0.01','p < 0.05','not significant'],ncol=4,loc='lower center',frameon=False,fontsize=8,bbox_to_anchor=(.5,-.04)); fig.tight_layout(rect=(0,.04,1,1)); fig.savefig(fn,bbox_inches='tight'); plt.close()
two('fig5.png','success','(a) Success (exact McNemar test)','score','(b) BARN score (Wilcoxon signed-rank test)',False)
two('fig7.png','time','(a) Completion time','eff','(b) Path efficiency',True)
# Fig 6 distributions
fig,ax=plt.subplots(1,2,figsize=(7.0,.28*len(P)+.9),sharey=True)
for x,(m,l) in zip(ax,(('eff','Path efficiency (1 = straight line)'),('acc','RMS acceleration (m/s²)'))):
    for i,a in enumerate(P):
        v=D[(D.planner==a)&(D.success==1)][m].dropna(); q=np.percentile(v,[5,25,50,75,95])
        x.plot(q[[0,4]],[i,i],color=COL[a],lw=1.2); x.add_patch(Rectangle((q[1],i-.27),q[3]-q[1],.54,color=COL[a],lw=0)); x.plot([q[2]]*2,[i-.27,i+.27],color='white',lw=1.8)
    x.set_xlabel(l); x.grid(axis='x',color='#e9e9e9',lw=.6); x.set_axisbelow(True); x.spines['left'].set_visible(False); x.tick_params(length=0); x.autoscale_view()
ax[0].set_yticks(range(len(P)),[f"{NAME[a]} (n={int(D[(D.planner==a)&(D.success==1)].eff.notna().sum())})" for a in P]); ax[0].invert_yaxis(); fig.tight_layout(); fig.savefig('fig6.png',bbox_inches='tight'); plt.close()
# Fig 8 complementarity
S=D.pivot(index='world',columns='planner',values='success'); n=len(P)
fig,ax=plt.subplots(figsize=(4.9,3.5)); cm=matplotlib.colors.LinearSegmentedColormap.from_list('b',['#eaf3fd','#257de0','#0f3f78'])
for i in range(n):
    for j in range(i+1):
        u=int(S[[P[i],P[j]]].max(axis=1).sum()); f=(u-215)/85; ax.add_patch(Rectangle((j-.48,i-.48),.96,.96,facecolor=cm(f),edgecolor='#191919' if i==j else 'none',lw=.9)); ax.text(j,i,str(u),ha='center',va='center',fontsize=8,color='white' if f>.45 else '#191919')
ax.set_xlim(-.5,n-.5); ax.set_ylim(n-.5,-.5); ax.set_xticks(range(n),[NAME[a] for a in P],rotation=40,ha='right'); ax.set_yticks(range(n),[NAME[a] for a in P]); ax.tick_params(length=0); [s.set_visible(False) for s in ax.spines.values()]
fig.savefig('fig8.png',bbox_inches='tight'); plt.close()
