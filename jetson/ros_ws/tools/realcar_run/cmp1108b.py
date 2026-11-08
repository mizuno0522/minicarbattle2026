import sys, yaml, numpy as np, time
Z=np.load('truth_1108.npz'); print(list(Z.keys()))
W=np.array(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['outer_u2']['waypoints'],float)
seg=np.diff(W,axis=0);L=np.linalg.norm(seg,axis=1);S0=np.r_[0,np.cumsum(L)];TOT=S0[-1]
g=(Z['inl']>=0.55)
t=Z['t'][g];x=Z['x'][g];y=Z['y'][g];xf=Z['x_fus'][g];yf=Z['y_fus'][g]
p=np.stack([x,y],1)[:,None];a=W[None,:-1];d=seg[None]
u=np.clip(((p-a)*d).sum(-1)/(L**2)[None],0,1);q=a+u[...,None]*d;e=np.linalg.norm(p-q,axis=-1);i=e.argmin(1);k=np.arange(len(x))
s=S0[i]+u[k,i]*L[i];tx=seg[i,0]/L[i];ty=seg[i,1]/L[i]
dx=xf-x;dy=yf-y;along=dx*tx+dy*ty;lat=-dx*ty+dy*tx
ok=e[k,i]<0.6
# 区間の場所
print('s→場所:');
for s0 in range(0,40,2):
    j=np.searchsorted(S0,s0+1)-1;j=min(j,len(L)-1);r=(s0+1-S0[j])/L[j];P=W[j]+r*seg[j];print(f'  s{s0:2d}-{s0+2:<2d} ({P[0]:5.2f},{P[1]:5.2f}) 向き{np.degrees(np.arctan2(seg[j,1],seg[j,0])):+5.0f}')
brk=np.r_[0,np.where(np.diff(t)>3.0)[0]+1,len(t)]
print('\n区間ごとの全走行まとめ (前後 + は融合が先、横 + は融合が進行方向左):')
print(' s区間    n   前後中央  前後25〜75%   横中央  |誤差|>0.5の割合')
for s0 in range(0,40,2):
    m=ok&(s>=s0)&(s<s0+2)
    if m.sum()<10: continue
    E_=np.hypot(dx[m],dy[m])
    print(f' {s0:2d}-{s0+2:<2d} {m.sum():5d}  {np.median(along[m]):+6.2f}  ({np.percentile(along[m],25):+5.2f}〜{np.percentile(along[m],75):+5.2f})  {np.median(lat[m]):+6.2f}   {np.mean(E_>0.5)*100:4.0f}%')
print('\n走行ごとの最大の誤差:')
for A,B in zip(brk[:-1],brk[1:]):
    if B-A<100: continue
    E_=np.hypot(dx[A:B],dy[A:B]); j=A+E_.argmax()
    print(f' {time.strftime("%H:%M:%S",time.localtime(t[A]))} n{B-A:5d} 誤差中央 {np.median(E_):.2f} 90% {np.percentile(E_,90):.2f} 最大 {E_.max():.2f} at 真({x[j]:.2f},{y[j]:.2f}) 融合({xf[j]:.2f},{yf[j]:.2f})')
