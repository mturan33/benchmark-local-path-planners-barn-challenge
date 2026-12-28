"""Computes every number of the paper: outcomes, BARN score, motion metrics, paired tests, planner pairs.
usage: python3 analyze.py PATH_TO_the-barn-challenge   (after load.py)
writes runs.csv, outcomes.csv, metrics.csv, tests.json"""
import pickle,json,itertools,os,sys,numpy as np,pandas as pd
from scipy import stats
from statsmodels.stats.multitest import multipletests
REPO=sys.argv[1]  # clone of github.com/Daffan/the-barn-challenge with all branches
BARN=REPO+'/jackal_helper/worlds/BARN/path_files/path_%d.npy'
T=pickle.load(open('runs.pkl','rb'))
NAME={'dwa':'DWA','fastdwa':'FastDWA','dwa_default':'DWA-default','eband':'EBand','teb':'TEB','e2e':'E2E','lflh':'LfLH','applr':'APPLR'}
P=[a for a in ['teb','eband','dwa','dwa_default','fastdwa','e2e','lflh','applr'] if (a,0) in T]
START={a:(-2.25) for a in P}
def opt_len(a,w):
    r=0.075; rs=-r-60*r; cs=r+5
    p=np.load(BARN%w)*(2*r)+np.array([rs,cs]); s=np.array([START[a],3.0]); g=s+np.array([0,10.])
    p=np.vstack([s,p,g]); return np.hypot(*np.diff(p,axis=0).T).sum()
def resample(q,ds):
    d=np.r_[0,np.cumsum(np.hypot(*np.diff(q,axis=0).T))]; k=np.r_[True,np.diff(d)>0]; q=q[k];d=d[k]
    if d[-1]<2*ds: return None
    s=np.arange(0,d[-1],ds); return np.c_[np.interp(s,d,q[:,0]),np.interp(s,d,q[:,1])]
rows=[]
for a in P:
    for w in range(300):
        e=T[a,w]; out=e['out']; 
        r=dict(planner=a,world=w,out=out,success=int(out=='succeeded'),nm_logged=e['nm'],time=e['time'])
        ot=opt_len(a,w)/2; r['opt_time']=ot
        t=e['time']
        r['score']=ot/np.clip(t,2*ot,8*ot) if out=='succeeded' and t==t else (np.nan if out=='succeeded' else 0.)
        p=e['p']
        if len(p)>20:
            q=p[:,1:]; seg=np.hypot(*np.diff(q,axis=0).T); 
            q1=q[::5]; L=np.hypot(*np.diff(np.vstack([q1,q[-1:]]),axis=0).T).sum()  # 0.5 s sampling: 1 cm rounding does not add length
            r['L']=L; r['eff']=np.hypot(*(q[-1]-q[0]))/L if L>0 else np.nan
            r['maxdev']=np.abs(q[:,0]-START[a]).max()
            z=resample(q1,0.25)
            if z is not None and len(z)>2:
                th=np.arctan2(*np.diff(z,axis=0).T[::-1]); dth=(np.diff(th)+np.pi)%(2*np.pi)-np.pi; r['turn']=np.abs(dth).sum()
            tt=p[:,0]; g=np.arange(tt[0],tt[-1],0.5); x=np.interp(g,tt,q[:,0]); y=np.interp(g,tt,q[:,1])
            v=np.hypot(np.diff(x),np.diff(y))/0.5; r['vmean']=L/(tt[-1]-tt[0]); 
            if len(v)>2: r['acc']=np.sqrt(np.mean((np.diff(v)/0.5)**2))
            # stalls: less than 0.05 m of progress within 2 s
            last=q[0]; lt=tt[0]; n=0
            for i in range(1,len(tt)):
                if np.hypot(*(q[i]-last))>0.05: last=q[i]; lt=tt[i]
                elif tt[i]-lt>2.0: n+=1; lt=tt[i]
            r['stall']=n
        rows.append(r)
D=pd.DataFrame(rows); D.to_csv('runs.csv',index=False)
def wilson(k,n,z=1.96):
    p=k/n; d=1+z*z/n; c=(p+z*z/2/n)/d; h=z*np.sqrt(p*(1-p)/n+z*z/4/n/n)/d; return c-h,c+h
rng=np.random.default_rng(0)
def boot(x,n=10000):
    x=np.asarray(x,float); x=x[~np.isnan(x)]; m=x[rng.integers(0,len(x),(n,len(x)))].mean(1); return x.mean(),*np.percentile(m,[2.5,97.5]),len(x)
O=[]
for a in P:
    d=D[D.planner==a]; k=d.success.sum(); lo,hi=wilson(k,300); c=(d.out=='collided').sum(); cl,ch=wilson(300-c,300)
    s=d.score.fillna(d.opt_time/np.clip(np.nanmedian(d.time[d.success==1]),0,1e9)) if False else d.score
    O.append(dict(planner=a,success=k,coll=c,timeout=(d.out=='timeout').sum(),sr=k/3,lo=lo*100,hi=hi*100,cf=(300-c)/3,cfl=cl*100,cfh=ch*100,score=boot(s)[0],slo=boot(s)[1],shi=boot(s)[2],
      sr297=d[~d.world.isin([100,150,200])].success.mean()*100,pen=np.where(d.success==1,d.time,100.)[~(d.success.eq(1)&d.time.isna())].mean()))
O=pd.DataFrame(O).set_index('planner'); print(O.round(3).to_string())
M=[]
for m in ['time','eff','turn','maxdev','acc','stall','L','vmean']:
    for a in P:
        x=D[(D.planner==a)&(D.success==1)][m]; b=boot(x); M.append(dict(metric=m,planner=a,mean=b[0],lo=b[1],hi=b[2],n=b[3],median=np.nanmedian(x)))
M=pd.DataFrame(M); print(M.round(3).to_string())
# pairwise tests
pairs=list(itertools.combinations(P,2)); res={}
S=D.pivot(index='world',columns='planner',values='success')
pv=[];info=[]
for a,b in pairs:
    n10=((S[a]==1)&(S[b]==0)).sum(); n01=((S[a]==0)&(S[b]==1)).sum(); pv.append(stats.binomtest(min(n10,n01),n10+n01).pvalue if n10+n01 else 1); info.append((int(n10),int(n01)))
adj=multipletests(pv,method='holm')[1]; res['success']={f'{a}|{b}':dict(n10=i[0],n01=i[1],p=float(p)) for (a,b),i,p in zip(pairs,info,adj)}
def wil(m,allmaps):
    V=D.pivot(index='world',columns='planner',values=m); pv=[];info=[]
    for a,b in pairs:
        q=V[[a,b]].copy()
        if not allmaps: q=q[(S[a]==1)&(S[b]==1)]
        q=q.dropna(); d=q[a]-q[b]
        pv.append(stats.wilcoxon(q[a],q[b]).pvalue if (d!=0).any() and len(q)>9 else 1.); info.append((len(q),float(d.median())))
    adj=multipletests(pv,method='holm')[1]; return {f'{a}|{b}':dict(n=i[0],med=i[1],p=float(p)) for (a,b),i,p in zip(pairs,info,adj)}
res['score']=wil('score',True)
for m in ['time','eff','turn','acc','stall']: res[m]=wil(m,False)
json.dump(res,open('tests.json','w'),indent=1); O.to_csv('outcomes.csv'); M.to_csv('metrics.csv',index=False)
for m in res:
    print('==',m); 
    for k,v in res[m].items(): print('  ',k,{x:(round(y,4) if isinstance(y,float) else y) for x,y in v.items()})
# complementarity
fails=300-0; u=S.max(axis=1).sum(); print('solved by at least one',u,'by all',S.min(axis=1).sum())
for k in (2,3):
    b=sorted(((S[list(c)].max(axis=1).sum(),c) for c in itertools.combinations(P,k)),reverse=True)[:4]; print(k,b)
print('score check, max difference to the logged BARN metric:',D.eval('abs(score-nm_logged)').max())
from subprocess import check_output
import yaml
c=yaml.safe_load(check_output(['git','-C',REPO,'show','origin/applr:applr/data/param_policy/config.yaml']))['condor_config']['worlds']; tr=set(c)
for a in P:
    x=S[a]; k1=int(x[x.index.isin(tr)].sum()); k0=int(x[~x.index.isin(tr)].sum()); n0=300-len(tr)
    print('APPLR maps:' if a=='applr' else a, f'{k1}/{len(tr)} {k1/len(tr):.3f}', f'{k0}/{n0} {k0/n0:.3f}', 'Fisher p',round(stats.fisher_exact([[k1,len(tr)-k1],[k0,n0-k0]])[1],3))
