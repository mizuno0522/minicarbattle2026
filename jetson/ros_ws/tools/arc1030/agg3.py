import json,glob,re,statistics as st,collections
D='/home/jetson/ros_ws/scratchpad/sim_real1012'
g=collections.defaultdict(list)
for f in glob.glob(D+'/res_s*_*.json'):
    m=re.search(r'res_s([ABC][23])_(\d+)\.json',f)
    if not m: continue
    c=m.group(1); t='s%s_%s'%(c,m.group(2))
    d=json.load(open(f)); L=open(f'{D}/launch_{t}.log',errors='ignore').read()
    g[c].append(dict(ok=d['completed'],T=d['total_time_s'],res=d['rescues'],wall=d['wall_hits'],wf=d['wall_contact_frac'],
        aeb=L.count('強制ブレーキ'),coll=L.count('衝突検出'),bcl=d['body_clear_min_m']))
for c in ['A3','B3','C3','A2','B2']:
    r=g.get(c,[])
    if not r: continue
    T=[x['T'] for x in r if x['ok']]
    print(f"{c} n={len(r)} 完走{sum(x['ok'] for x in r)} 時間 平均{st.mean(T):.2f} 中央{st.median(T):.2f} 範囲{min(T):.2f}-{max(T):.2f} "
          f"救済{sum(x['res'] for x in r)} 壁{sum(x['wall'] for x in r)} (当たった本 {sum(x['wall']>0 for x in r)}) 接触率{st.mean(x['wf'] for x in r):.4f} "
          f"強制B{sum(x['aeb'] for x in r)} 衝突検出{sum(x['coll'] for x in r)}")
