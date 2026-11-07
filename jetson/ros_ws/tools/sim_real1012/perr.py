import sqlite3,glob,sys,numpy as np,math
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
for tag in sys.argv[1:]:
    db=sqlite3.connect(glob.glob(f'bag_{tag}/*.db3')[0]); tp={n:i for i,n in db.execute('select id,name from topics')}
    def rd(n): return np.array([(t/1e9,m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x) for t,d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tp[n],)) for m in [deserialize_message(d,Odometry)]])
    tr=rd('/sim/odom_truth'); fu=rd('/fusion/odom')
    fx=np.interp(tr[:,0],fu[:,0],fu[:,1]); fy=np.interp(tr[:,0],fu[:,0],fu[:,2]); e=np.hypot(fx-tr[:,1],fy-tr[:,2])
    # 1 m 格子で 90% 値
    cells={}
    for x,y,ee in zip(tr[:,1],tr[:,2],e): cells.setdefault((int(x),int(y)),[]).append(ee)
    bad=sorted(((np.percentile(v,90),k) for k,v in cells.items() if len(v)>20),reverse=True)[:6]
    print(tag,'全体 90%',f'{np.percentile(e,90):.2f}','最悪の格子:',' '.join(f'({k[0]}〜{k[0]+1},{k[1]}〜{k[1]+1}) {p:.2f}' for p,k in bad))
