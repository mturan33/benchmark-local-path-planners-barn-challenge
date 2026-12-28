"""Collects outcome, time, score and positions of the 2,400 runs in runs.pkl.
usage: python3 load.py ../results/runs_2400.csv ../results/positions.csv.gz"""
import sys,pickle,numpy as np,pandas as pd
KEY={'TEB':'teb','EBand':'eband','DWA':'dwa','DWA-default':'dwa_default','FastDWA':'fastdwa','e2e':'e2e','LfH':'lflh','APPLR':'applr'}
d=pd.read_csv(sys.argv[1]); q=pd.concat([pd.read_csv(f) for f in sys.argv[2:]])
ok=d[(d.outcome!='none')&d.speed.between(.70,.80)].sort_values('attempt').groupby(['planner','map']).first().reset_index()
assert (ok.attempt>=1).all() and len(ok)==8*300,len(ok)
print('not the first try:',ok[ok.attempt>1][['planner','map','attempt']].to_string())
g={k:v[['t','x','y']].to_numpy(float) for k,v in q.groupby(['planner','map'])}; T={}
for r in ok.itertuples():
    p=g.get((r.planner,r.map),np.zeros((0,3))); assert len(p),(r.planner,r.map)
    T[KEY[r.planner],r.map]=dict(out=r.outcome,time=r.time,nm=r.metric,p=p,speed=r.speed)
pickle.dump(T,open('runs.pkl','wb')); s=ok.groupby('planner').speed.agg(['mean','min','max']); print(s,ok.speed.min(),ok.speed.max())
