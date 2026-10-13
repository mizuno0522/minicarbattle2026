#!/usr/bin/env python3
"""sim の bag の時系列を出す。usage: trace.py <bag> <t0> <t1> [step]  (t は発進からの秒)"""
import sqlite3,glob,numpy as np,math,sys
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from minicar_msgs.msg import DriveCommand
from std_msgs.msg import Float32
from rcl_interfaces.msg import Log
B=sys.argv[1]; T0=float(sys.argv[2]); T1=float(sys.argv[3]); st=float(sys.argv[4]) if len(sys.argv)>4 else 0.25
db=sqlite3.connect(glob.glob(B+'/*.db3')[0]); tp={n:i for i,n in db.execute('select id,name from topics')}
def rd(name,typ,f): return np.array([(t/1e9,)+tuple(f(deserialize_message(d,typ))) for t,d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tp[name],))])
pose=lambda m:(m.pose.pose.position.x,m.pose.pose.position.y,2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w),m.twist.twist.linear.x)
o=rd('/sim/odom_truth',Odometry,pose); f=rd('/fusion/odom',Odometry,pose); a=rd('/actuator_cmd',DriveCommand,lambda m:(m.throttle_norm,m.steer_norm)); sp=rd('/arbiter/speed_target',Float32,lambda m:(m.data,))
t0=o[np.argmax(o[:,4]>0.05),0]
logs=[(t/1e9-t0,deserialize_message(d,Log)) for t,d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tp['/rosout'],))]
li=0
for dt in np.arange(T0,T1,st):
    while li<len(logs) and logs[li][0]<dt:
        if logs[li][0]>=T0 and logs[li][1].name not in ('surface_estimator','zone_estimator'): print('      [%.2f %s] %s'%(logs[li][0],logs[li][1].name,logs[li][1].msg[:110]))
        li+=1
    i=min(len(o)-1,np.searchsorted(o[:,0],t0+dt)); j=min(len(f)-1,np.searchsorted(f[:,0],t0+dt)); k=min(len(a)-1,np.searchsorted(a[:,0],t0+dt)); q=min(len(sp)-1,np.searchsorted(sp[:,0],t0+dt))
    print('%.2f truth %.2f %.2f yaw %+.2f v %.2f | fus %.2f %.2f yaw %+.2f v %.2f | tgt %.2f thr %+.2f st %+.2f'%(dt,*o[i,1:],*f[j,1:],sp[q,1],*a[k,1:]))
