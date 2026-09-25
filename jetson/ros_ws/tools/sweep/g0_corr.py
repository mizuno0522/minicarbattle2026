#!/usr/bin/env python3
"""推定器 (speed_profile) の予測と sim の実測を候補線ごとに突き合わせ、順位相関を出す。"""
import json, os, sys, subprocess, statistics as st, collections
WS='/home/mizuno/minicarbattle2026/jetson/ros_ws'
rows=[json.loads(l) for l in open(f'{WS}/scratchpad/sweep/g0_results.jsonl')]
jobs=json.load(open(f'{WS}/scratchpad/sweep/g0_jobs.json'))
route_of={(j['phase'],j['label']):j['route'] for j in jobs}
scen=sys.argv[1] if len(sys.argv)>1 else 'qualify_nocam'
g=collections.OrderedDict()
for r in rows:
    if r['scen']!=scen or not r.get('result') or r['laps']!=3: continue
    g.setdefault(r['label'],[]).append(r)
routes=sorted({route_of[(rs[0]['phase'],lab)] for lab,rs in g.items()})
env=dict(os.environ, PYTHONNOUSERSITE='1', OMP_NUM_THREADS='1')
subprocess.run(['nice','-n','10','python3',f'{WS}/tools/speed_profile.py','--route',*routes,'--quiet','--json','/tmp/g0_pred.json'],env=env,check=True)
pred={p['route']:p for p in json.load(open('/tmp/g0_pred.json'))}
table=[]
for lab,rs in g.items():
    rt=route_of[(rs[0]['phase'],lab)]; p=pred[rt]
    sc=[r['result']['score_s'] for r in rs]; lap=[r['result']['lap_time_s'] for r in rs]
    table.append((lab,len(rs),p['lap_s'],p['three_laps_s'],st.median(lap),st.median(sc),min(sc),max(sc),p['R_min_limiting']))
table.sort(key=lambda t:t[2])
print(f'scen={scen}   {"label":18} {"n":>2} {"予測lap":>7} {"予測3周":>7} {"実lap":>6} {"実3周(中央値)":>12} {"範囲":>13} {"R_min律速":>8}')
for t in table:
    print(f'{"":19}{t[0]:18} {t[1]:>2} {t[2]:7.2f} {t[3]:7.2f} {t[4]:6.2f} {t[5]:12.2f} {t[6]:6.2f}〜{t[7]:5.2f} {t[8]:8.3f}')
def rank(v):
    o=sorted(range(len(v)),key=lambda i:v[i]); r=[0]*len(v)
    for k,i in enumerate(o): r[i]=k
    return r
if len(table)>=3:
    a=rank([t[2] for t in table]); b=rank([t[5] for t in table]); n=len(a)
    rho=1-6*sum((x-y)**2 for x,y in zip(a,b))/(n*(n*n-1))
    ratio=[t[5]/t[3] for t in table]
    print(f'Spearman ρ (予測 lap vs 実 3周 中央値) = {rho:.2f}  (n={n})   実/予測 の比 {min(ratio):.3f}〜{max(ratio):.3f}')
