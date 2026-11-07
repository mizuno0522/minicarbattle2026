import sys,math,glob,sqlite3,numpy as np,yaml
sys.path.insert(0,'/home/jetson/ros_ws/src/minicar_sim/scripts')
from course import default_course
W=np.asarray(default_course(use_shortcut=False,narrow_divider=True).wall_segments(),float)
a=W[:,:2]; dv=W[:,2:]-a; L2=np.maximum(1e-9,(dv*dv).sum(1))
def sdf(P):
    u=np.clip(((P[:,None,:]-a[None])*dv[None]).sum(2)/L2[None],0,1); q=a[None]+u[...,None]*dv[None]
    e=P[:,None,:]-q; d=np.hypot(e[...,0],e[...,1]); j=d.argmin(1); i=np.arange(len(P))
    return d[i,j], e[i,j]/np.maximum(d[i,j],1e-9)[:,None]
R=yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml')); R=R.get('routes',R)
r=R['outer_u2']; P=np.array(r['waypoints'] if isinstance(r,dict) else r,float)[:,:2]
def length(P,closed=True): Q=np.r_[P,P[:1]] if closed else P; return np.hypot(*np.diff(Q,axis=0).T).sum()
def resample(P,ds=0.05):
    Q=np.r_[P,P[:1]]; s=np.r_[0,np.cumsum(np.hypot(*np.diff(Q,axis=0).T))]; ss=np.arange(0,s[-1],ds)
    return np.c_[np.interp(ss,s,Q[:,0]),np.interp(ss,s,Q[:,1])]
def curv(P,span=10):
    th=np.unwrap(np.arctan2(np.gradient(np.r_[P[:,1],P[:1,1]])[:-1],np.gradient(np.r_[P[:,0],P[:1,0]])[:-1]))
    return (np.roll(th,-span)-np.roll(th,span))/(2*span*0.05)
print(f'outer_u2 の長さ {length(P):.2f} m')
for CL,KMAX in ((0.22,1.15),(0.22,9.0)):
    Q=resample(P)
    for it in range(400):
        mid=0.5*(np.roll(Q,1,0)+np.roll(Q,-1,0)); Qn=Q+0.5*(mid-Q)
        d,n=sdf(Qn); bad=d<CL; Qn[bad]+=n[bad]*(CL-d[bad])[:,None]
        if KMAX<5:
            k=np.abs(curv(Qn)); over=k>KMAX
            Qn[over]=Q[over]   # 曲率を超える所は動かさない (縮めない)
        Q=Qn
        if it%50==49: Q=resample(Q)
    print(f'ひもを張った線 (壁から {CL} m・曲率 ≤ {KMAX if KMAX<5 else "制限なし"}): {length(Q):.2f} m')
    np.save(f'/tmp/claude-1000/-home-jetson-ros-ws/210b50c5-ddf3-42f0-8d06-4d40a2d20d6a/scratchpad/taut_{KMAX}.npy',Q)
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
db=sqlite3.connect(glob.glob('bag_qw3_v3_4/*.db3')[0]); tp={n:i for i,n in db.execute('select id,name from topics')}
tr=np.array([(m.pose.pose.position.x,m.pose.pose.position.y) for t,d_ in db.execute('select timestamp,data from messages where topic_id=? order by timestamp',(tp['/sim/odom_truth'],)) for m in [deserialize_message(d_,Odometry)]])
dist=np.hypot(*np.diff(tr,axis=0).T).sum(); print(f'実際に通った線: 3 周 {dist:.2f} m → 1 周 {dist/3:.2f} m (発進・停止を含む)')
