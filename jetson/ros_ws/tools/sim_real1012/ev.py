import sqlite3,glob,sys,re,math,numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand
D='/home/jetson/ros_ws/scratchpad/sim_real1012'
for tag in sys.argv[1:]:
    db=sqlite3.connect(glob.glob(f'{D}/bag_{tag}/*.db3')[0]); tp={n:i for i,n in db.execute('select id,name from topics')}
    def rd(n,typ,f): return np.array([(t/1e9,)+tuple(f(deserialize_message(d,typ))) for t,d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tp[n],))])
    tr=rd('/sim/odom_truth',Odometry,lambda m:(m.pose.pose.position.x,m.pose.pose.position.y,math.hypot(m.twist.twist.linear.x,m.twist.twist.linear.y)))
    fu=rd('/fusion/odom',Odometry,lambda m:(m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x))
    sp=rd('/arbiter/speed_target',Float32,lambda m:(m.data,))
    ac=rd('/actuator_cmd',DriveCommand,lambda m:(m.steer_norm,m.throttle_norm))
    print('==',tag)
    for l in open(f'{D}/launch_{tag}.log'):
        m=re.search(r'\[(\d{10}\.\d+)\] \[(\w+)\]: (.*(強制ブレーキ|衝突検出|スタック検出).*)',l)
        if not m: continue
        t=float(m.group(1)); g=lambda A,k: np.interp(t,A[:,0],A[:,k])
        print(f'  ({g(tr,1):5.2f},{g(tr,2):5.2f}) 真の速さ {g(tr,3):.2f} 目標 {g(sp,1):.2f} 融合のずれ {math.hypot(g(fu,1)-g(tr,1),g(fu,2)-g(tr,2)):.2f} m 舵 {g(ac,1):+.2f} thr {g(ac,2):+.2f} | {m.group(3)[:60]}')
