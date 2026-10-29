import json,glob,re,statistics as st,collections
D='/home/jetson/ros_ws/scratchpad/sim_real1012'
g=collections.defaultdict(list)
for f in glob.glob(D+'/res_t*_*.json'):
    m=re.search(r'res_t([AB][23])_(\d+)\.json',f)
    if not m: continue
    d=json.load(open(f)); L=open(f"{D}/launch_t{m.group(1)}_{m.group(2)}.log",errors='ignore').read()
    g[m.group(1)].append(dict(ok=d['completed'],T=d['total_time_s'],res=d['rescues'],wall=d['wall_hits'],bc=d['body_clear_min_m'],
      jit=d['steer_jitter'],yj=d['yawrate_jitter'],ref=d['ref_err_p95'],aeb=L.count('強制ブレーキ'),fb=L.count('path_follow')))
for c in ['A3','B3','A2','B2']:
    r=g.get(c,[]);
    if not r: continue
    T=[x['T'] for x in r if x['ok']]; M=lambda k: st.mean(x[k] for x in r)
    print(f"{c} n={len(r)} 完走{sum(x['ok'] for x in r)} 平均{st.mean(T):.2f} 中央{st.median(T):.2f} 範囲{min(T):.2f}-{max(T):.2f} 救済{sum(x['res'] for x in r)} 壁{sum(x['wall'] for x in r)}({sum(x['wall']>0 for x in r)}本) "
          f"余裕最小{min(x['bc'] for x in r):.3f} 舵振れ{M('jit'):.4f} ヨー振れ{M('yj'):.4f} 線ずれp95 {M('ref'):.3f} 強制B{sum(x['aeb'] for x in r)}")
