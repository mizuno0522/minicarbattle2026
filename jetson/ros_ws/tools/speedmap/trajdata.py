import sys,json,numpy as np,rosbag2_py,yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
D='/home/jetson/ros_ws/scratchpad/sim_real1012'
R=yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))
def route(name):
    r=R[name] if name in R else R['routes'][name]
    w=r['waypoints'] if isinstance(r,dict) else r
    return np.array(w,float)[:,:2]
P=route('outer_u'); S=np.concatenate([[0],np.cumsum(np.hypot(*np.diff(P,axis=0).T))])
def simlap(tag,lap=2):
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=f'{D}/bag_{tag}',storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
    ty={t.name:t.type for t in r.get_all_topics_and_types()}; r.set_filter(rosbag2_py.StorageFilter(topics=['/sim/odom_truth']))
    a=[]
    while r.has_next():
        tp,d,ts=r.read_next(); m=deserialize_message(d,get_message(ty[tp]))
        a.append((ts*1e-9,m.pose.pose.position.x,m.pose.pose.position.y,np.hypot(m.twist.twist.linear.x,m.twist.twist.linear.y)))
    a=np.array(a); s=np.array([S[np.argmin((P[:,0]-x)**2+(P[:,1]-y)**2)] for _,x,y,_ in a])
    wr=np.where(np.diff(s)<-20)[0]; k=slice(wr[lap-2]+1,wr[lap-1]+2)
    res=json.load(open(f'{D}/res_{tag}.json')); lt=res['lap_times']; laps=[lt[0]]+[b-a for a,b in zip(lt,lt[1:])]
    return a[k], laps
def thin(a,step=0.06):
    out=[a[0]]
    for p in a[1:]:
        if np.hypot(p[1]-out[-1][1],p[2]-out[-1][2])>=step: out.append(p)
    return np.array(out)
out={}
for tag,lab in [(sys.argv[1],'simB3'),(sys.argv[2],'simB2')]:
    a,laps=simlap(tag); a=thin(a)
    out[lab]=dict(tag=tag,laps=[round(x,2) for x in laps],pts=[[round(x,3),round(y,3),round(v,2)] for _,x,y,v in a],
                  vmax=round(float(a[:,3].max()),2),vmean=round(float(a[:,3].mean()),2))
z=np.load('/home/jetson/ros_ws/scratchpad/realcar_run/truth_20261029_154045.npz')
# LiDAR の当て直しの位置は時々飛ぶ (トンネルなど) ので、位置を 9 点 (0.2 s) の中央値で均し、
# 速度は 0.5 s 窓の Savitzky-Golay の微分から出す (録画の v は当て直しの差分で 5% ほど外れ値)
from scipy.signal import medfilt, savgol_filter
t=z['t']; dt=float(np.median(np.diff(t)))
xm=medfilt(z['x'],9); ym=medfilt(z['y'],9)
vx=savgol_filter(xm,21,2,deriv=1,delta=dt); vy=savgol_filter(ym,21,2,deriv=1,delta=dt)
xm=savgol_filter(xm,9,2); ym=savgol_filter(ym,9,2)
vm=np.clip(np.hypot(vx,vy),0,4.0)
mv=np.where(vm>0.15)[0]; i0,i1=mv[0],mv[-1]
a=thin(np.stack([t,xm,ym,vm],1)[i0:i1+1])
out['real']=dict(tag='20261029_154045',dur=round(float(z['t'][i1]-z['t'][i0]),1),pts=[[round(x,3),round(y,3),round(v,2)] for _,x,y,v in a],
                 vmax=round(float(a[:,3].max()),2),vmean=round(float(a[:,3].mean()),2))
out['ref']=[[round(x,3),round(y,3)] for x,y in P[::3]]
json.dump(out,open(sys.argv[3],'w'))
for k,v in out.items():
    if k!='ref': print(k,{kk:vv for kk,vv in v.items() if kk!='pts'},len(v['pts']))
