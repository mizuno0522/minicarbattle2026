import sqlite3,glob,sys,math,numpy as np
sys.path.insert(0,'/home/jetson/ros_ws/src/minicar_sim/scripts')
from course import default_course
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
tag=sys.argv[1]; D='/home/jetson/ros_ws/scratchpad/sim_real1012'
db=sqlite3.connect(glob.glob(f'{D}/bag_{tag}/*.db3')[0]); tp={n:i for i,n in db.execute('select id,name from topics')}
def q(n): return db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tp[n],))
tr=np.array([(t/1e9,m.pose.pose.position.x,m.pose.pose.position.y,2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w)) for t,d in q('/sim/odom_truth') for m in [deserialize_message(d,Odometry)]])
fu=np.array([(t/1e9,m.pose.pose.position.x,m.pose.pose.position.y) for t,d in q('/fusion/odom') for m in [deserialize_message(d,Odometry)]])
W=np.array(default_course().walls,float)
def wd(P):
    a=W[:,:2]; dd=W[:,2:]-a; L2=np.maximum(1e-9,(dd**2).sum(1))
    u=np.clip(((P[:,None,:]-a[None])*dd[None]).sum(2)/L2[None],0,1); qq=a[None]+u[...,None]*dd[None]
    return np.hypot(*(P[:,None,:]-qq).transpose(2,0,1)).min(1)
X0,X1,Y0,Y1=[float(v) for v in sys.argv[2].split(',')]
stats=[]
for k,(t,d) in enumerate(q('/scan_raw')):
    t/=1e9
    i=np.searchsorted(tr[:,0],t); 
    if i>=len(tr): break
    x,y,th=tr[i,1:]
    if not (X0<=x<=X1 and Y0<=y<=Y1): continue
    m=deserialize_message(d,LaserScan); r=np.array(m.ranges); a=m.angle_min+np.arange(len(r))*m.angle_increment
    ok=np.isfinite(r)&(r>0.1)&(r<20)
    P=np.c_[x+r[ok]*np.cos(th+a[ok]),y+r[ok]*np.sin(th+a[ok])]
    e=wd(P); bad=e>0.15
    fe=math.hypot(np.interp(t,fu[:,0],fu[:,1])-x,np.interp(t,fu[:,0],fu[:,2])-y)
    stats.append((t,x,y,th,ok.sum(),bad.sum(),fe, a[ok][bad], r[ok][bad], P[bad]))
print('scans',len(stats))
for s in stats[::max(1,len(stats)//25)]:
    t,x,y,th,n,nb,fe,ab,rb,Pb=s
    if nb:
        hist=np.histogram(np.degrees(ab),bins=[-100,-60,-30,-10,10,30,60,100])[0]
    else: hist=[]
    print(f'({x:5.2f},{y:4.2f}) 向き {math.degrees(th):+5.0f} 点 {n} 壁外 {nb} 融合誤差 {fe:.2f} | 角度別 {list(hist)} 距離中央 {np.median(rb) if nb else 0:.2f} 例 {np.round(Pb[:3],2).tolist() if nb else ""}')
