import sqlite3,glob,sys,math,numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
D='/home/jetson/ros_ws/scratchpad/sim_real1012'
for tag in sys.argv[1:]:
    db=sqlite3.connect(glob.glob(f'{D}/bag_{tag}/*.db3')[0]); tp={n:i for i,n in db.execute('select id,name from topics')}
    def rd(n,f): return np.array([(t/1e9,)+tuple(f(deserialize_message(d,Odometry))) for t,d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tp[n],))])
    tr=rd('/sim/odom_truth',lambda m:(m.pose.pose.position.x,m.pose.pose.position.y,math.hypot(m.twist.twist.linear.x,m.twist.twist.linear.y)))
    fu=rd('/fusion/odom',lambda m:(m.twist.twist.linear.x,))
    vf=np.interp(tr[:,0],fu[:,0],fu[:,1]); vt=tr[:,3]; k=vt>0.5
    acc=np.gradient(vt,tr[:,0])
    ka=k&(acc>0.5); ks=k&(abs(acc)<0.3)
    print(f'{tag}: 融合−真 平均 {np.mean(vf[k]-vt[k]):+.2f} m/s | 加速中 {np.mean(vf[ka]-vt[ka]):+.2f} | 定速 {np.mean(vf[ks]-vt[ks]):+.2f} | 真の最高 {vt.max():.2f}')
