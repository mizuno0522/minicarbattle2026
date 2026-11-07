import pickle, math, sys, numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan, Imu
from minicar_msgs.msg import DriveCommand
from scipy.spatial import cKDTree
D=pickle.load(open(os.environ.get('PKL','circ.pkl'),'rb'))['msgs']
cmd=np.array([(t*1e-9,m.steer_norm,m.throttle_norm) for t,d in D['/actuator_cmd'] for m in [deserialize_message(d,DriveCommand)]])
imu=np.array([(t*1e-9,deserialize_message(d,Imu).angular_velocity.z) for t,d in D['/imu/data_raw']])
scans=D['/scan_raw']
# 区間: |舵|>0.9 かつ thr>0.1 が続くところ
k=(abs(cmd[:,1])>0.9)&(cmd[:,2]>0.1); segs=[]; i=0
while i<len(k):
    if k[i]:
        j=i
        while j+1<len(k) and (k[j+1] or cmd[j+1,0]-cmd[j,0]<0.3 and k[min(j+2,len(k)-1)]): j+=1
        if cmd[j,0]-cmd[i,0]>20: segs.append((cmd[i,0],cmd[j,0],np.sign(cmd[i:j,1].mean())))
        i=j+1
    else: i+=1
import datetime, os
RMAX=float(os.environ.get("RMAX","20")); MASK0=float(os.environ.get('M0','999')); MASK1=float(os.environ.get('M1','999'))
def pts(m):
    rr=np.array(m.ranges); a=m.angle_min+np.arange(len(rr))*m.angle_increment
    k=np.isfinite(rr)&(rr>0.3)&(rr<RMAX)&~((a>math.radians(MASK0))&(a<math.radians(MASK1))); return np.c_[rr[k]*np.cos(a[k]),rr[k]*np.sin(a[k])][::3]
def icp(src,tr,dst,R,t,it=25):
    for _ in range(it):
        q=src@R.T+t; dd,ii=tr.query(q); k=dd<0.15
        if k.sum()<30: break
        A=q[k]; B=dst[ii[k]]; ma=A.mean(0); mb=B.mean(0)
        U,S,Vt=np.linalg.svd((A-ma).T@(B-mb)); dR=(U@Vt).T
        if np.linalg.det(dR)<0: Vt[1]*=-1; dR=(U@Vt).T
        R=dR@R; t=dR@t+mb-dR@ma
    return R,t,(dd<0.05).mean()
yaw_t=imu[:,0]; yaw=np.concatenate([[0],np.cumsum(np.diff(yaw_t)*imu[1:,1])])
for (t0,t1,sg) in segs:
    S=[(ts*1e-9,deserialize_message(d,LaserScan)) for ts,d in scans if t0*1e9<=ts<=t1*1e9][::2]
    # 区間を 1 周ずつに切り、各周の先頭スキャンをキーに逐次 ICP (キーフレームを 0.3 s ごとに更新)
    pose=[]; key=pts(S[0][1]); tr=cKDTree(key); KR=np.eye(2); Kt=np.zeros(2); R=np.eye(2); t=np.zeros(2); ty=np.interp(S[0][0],yaw_t,yaw); kts=S[0][0]; fits=[]
    for ts,m in S:
        y=np.interp(ts,yaw_t,yaw); dth=y-ty; ty=y
        dR=np.array([[math.cos(dth),-math.sin(dth)],[math.sin(dth),math.cos(dth)]])
        cur=pts(m)
        # 現在姿勢はキー座標系で (R,t)
        R,t,fit=icp(cur,tr,key,R@dR,t); fits.append(fit)
        GR=KR@R; Gt=KR@t+Kt; pose.append((ts,Gt[0],Gt[1],math.atan2(GR[1,0],GR[0,0]),fit))
        if ts-kts>0.3:
            key=cur; tr=cKDTree(key); KR=GR; Kt=Gt; R=np.eye(2); t=np.zeros(2); kts=ts
    P=np.array(pose)
    # 1 周ずつ (ジャイロで 360 度) 円を当てはめ
    yw=np.interp(P[:,0],yaw_t,yaw); yw-=yw[0]; nl=int(abs(yw[-1])//(2*math.pi))
    Rs=[]; ws=[]; out=[]
    for L in range(1,nl):   # 1 周目 (発進の加速) は捨てる
        kk=(abs(yw)>=L*2*math.pi)&(abs(yw)<(L+1)*2*math.pi)
        x,y=P[kk,1],P[kk,2]; A=np.c_[2*x,2*y,np.ones_like(x)]; c=np.linalg.lstsq(A,x**2+y**2,rcond=None)[0]
        Rr=math.sqrt(c[2]+c[0]**2+c[1]**2); res=np.std(np.hypot(x-c[0],y-c[1])-Rr)
        T=P[kk,0][-1]-P[kk,0][0]; w=2*math.pi/T
        Rs.append(Rr); ws.append(w); out.append(f'{Rr:.3f}({res*100:.1f}cm)')
    Rs=np.array(Rs)
    st=datetime.datetime.fromtimestamp(t0).strftime('%H:%M:%S')
    print(f'{st} {"左" if sg>0 else "右"} 舵 {cmd[(cmd[:,0]>t0)&(cmd[:,0]<t1),1].mean():+.2f} {nl}周 照合一致率 {np.mean(fits):.2f}/最小 {np.min(fits):.2f}')
    print('  周ごとの半径(LiDAR位置):',' '.join(out))
    print(f'  半径 中央値 {np.median(Rs):.3f} m → 曲率 {1/np.median(Rs):.3f} 1/m (範囲 {1/Rs.max():.3f}〜{1/Rs.min():.3f})  ヨー {np.mean(ws):.3f} rad/s 速さ {np.median(Rs)*np.mean(ws):.2f} m/s')
    np.save(f'pose_{st.replace(":","")}.npy',P)
