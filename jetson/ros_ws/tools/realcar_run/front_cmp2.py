"""正面の LiDAR 距離 (実測) と、融合の姿勢から地図で引いた正面の壁の距離 (予測) の差 = 前後のずれ。
+ は 実測 > 予測 = 融合が先へ行き過ぎている。"""
import sys,math,sqlite3,numpy as np,time,yaml
sys.path.insert(0,'/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from course import default_course
W=np.asarray(default_course(use_shortcut=False,narrow_divider=True).wall_segments(),float)
ex=yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_fusion/config/fusion.yaml'))
def find(d,k):
    if isinstance(d,dict):
        for kk,v in d.items():
            if kk==k: return v
            r=find(v,k)
            if r is not None: return r
xw=find(ex,'match_extra_walls') or []
W2=np.vstack([W,np.array(xw,float).reshape(-1,4)]) if len(xw) else W
def ray(px,py,th,Wl):
    dx,dy=math.cos(th),math.sin(th);a=Wl[:,:2];b=Wl[:,2:]-a
    den=dx*b[:,1]-dy*b[:,0];ok=np.abs(den)>1e-9
    qx=a[:,0]-px;qy=a[:,1]-py
    tt=np.where(ok,(qx*b[:,1]-qy*b[:,0])/np.where(ok,den,1),np.inf);uu=np.where(ok,(qx*dy-qy*dx)/np.where(ok,den,1),-1)
    v=ok&(tt>0)&(uu>=0)&(uu<=1);return tt[v].min() if v.any() else np.inf
import glob
db=sqlite3.connect('file:b1108c/b1108c_0.db3?mode=ro',uri=True);tp={n:i for i,n in db.execute('select id,name from topics')}
OD=sys.argv[1] if len(sys.argv)>1 else None
dbo=sqlite3.connect('file:'+sorted(glob.glob(OD+'/*.db3'))[0]+'?mode=ro',uri=True) if OD else db
tpo={n:i for i,n in dbo.execute('select id,name from topics')}
o=np.array([(t/1e9,m.pose.pose.position.x,m.pose.pose.position.y,2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w),m.twist.twist.linear.x) for t,d in dbo.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tpo['/fusion/odom'],)) for m in [deserialize_message(d,Odometry)]])
oy=np.unwrap(o[:,3]);mvt=o[np.abs(o[:,4])>0.05,0]
R=[];ang=None;n=0
for ts,d in db.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp',(tp['/scan_raw'],int(o[0,0]*1e9),int(o[-1,0]*1e9))):
    t=ts/1e9;i=np.searchsorted(mvt,t)
    if not((i<len(mvt) and mvt[i]-t<0.5) or (i>0 and t-mvt[i-1]<0.5)): continue
    n+=1
    if n%3: continue
    m=deserialize_message(d,LaserScan)
    if ang is None: ang=m.angle_min+m.angle_increment*np.arange(len(m.ranges))
    r=np.asarray(m.ranges);c=np.abs(ang)<math.radians(1.5);rr=r[c];rr=rr[np.isfinite(rr)&(rr>0.05)]
    if len(rr)<3: continue
    meas=float(np.median(rr))
    x=np.interp(t,o[:,0],o[:,1]);y=np.interp(t,o[:,0],o[:,2]);th=np.interp(t,o[:,0],oy);v=np.interp(t,o[:,0],o[:,4])
    pred=ray(x,y,th,W2)
    R.append((t,x,y,th,v,meas,pred))
R=np.array(R);np.save((OD.rstrip('/')+'_front.npy') if OD else 'front_cmp.npy',R)
t,x,y,th,v,me,pr=R.T;hd=np.degrees(th)%360
ok=(me>0.3)&(me<3.8)&(pr<3.8)&(v>0.3);d=me-pr
def rep(name,m):
    a=d[m&ok]
    if len(a)<5: print(f'  {name}: n {len(a)}'); return
    print(f'  {name}: n {len(a):4d} 中央 {np.median(a):+5.2f}  |差| 中央 {np.median(np.abs(a)):.2f}  >0.3 {np.mean(np.abs(a)>0.3)*100:3.0f}%  >1.0 {np.mean(np.abs(a)>1.0)*100:3.0f}%')
print(OD)
rep('全体',np.ones(len(d),bool))
rep('L2 西行き',(hd>150)&(hd<210)&(y>2.0)&(y<3.2))
rep('L4 西行き',(hd>150)&(hd<210)&(y>5.0))
rep('L3 東行き',((hd<30)|(hd>330))&(y>3.4)&(y<4.8))
