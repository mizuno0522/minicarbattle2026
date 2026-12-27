import sqlite3,glob,sys,numpy as np
from rclpy.serialization import deserialize_message as D
from nav_msgs.msg import Odometry
for tag in sys.argv[1:]:
    db=sqlite3.connect(glob.glob(f'{tag}/*.db3')[0]); i=db.execute("select id from topics where name='/fusion/odom'").fetchone()[0]
    P=np.array([(m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x,m.pose.pose.orientation.z,m.pose.pose.orientation.w) for d, in db.execute('select data from messages where topic_id=? order by timestamp',(i,)) for m in [D(d,Odometry)]])
    t=P[:,0]-P[0,0]; dt=np.diff(t); yaw=2*np.arctan2(P[:,4],P[:,5]); dx,dy=np.diff(P[:,1]),np.diff(P[:,2]); al=dx*np.cos(yaw[1:])+dy*np.sin(yaw[1:]); vi=P[1:,3]*dt; k=(P[1:,3]>.8)&(np.hypot(dx,dy)<1.5)&(dt<.3)
    out=[]
    m=np.flatnonzero(k); mt=t[1:]
    for a in range(0,60,8):
        j=k&(mt>=a)&(mt<a+8)
        if vi[j].sum()>6: out.append(f'{al[j].sum()/vi[j].sum():.2f}')
    corr=np.abs(al-vi)[k]; print(tag,'位置の進み/速さの積算 全体',f'{al[k].sum()/vi[k].sum():.3f}','8秒ごと',' '.join(out),'補正の合計',f'{corr.sum():.1f} m  最大 {corr.max():.2f}  飛び(>1.5m) {(np.hypot(dx,dy)>1.5).sum()}')
