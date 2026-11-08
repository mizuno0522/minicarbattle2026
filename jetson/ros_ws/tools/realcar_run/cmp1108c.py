import sys,yaml,numpy as np,time
from scipy.ndimage import median_filter
Z=np.load(sys.argv[1] if len(sys.argv)>1 else 'truth2_1108.npz')
W=np.array(yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))['outer_u2']['waypoints'],float)
seg=np.diff(W,axis=0);L=np.linalg.norm(seg,axis=1);S0=np.r_[0,np.cumsum(L)]
t=Z['t'];x=Z['x'];y=Z['y'];inl=Z['inl'];na=Z['nalong'];xf=Z['x_fus'];yf=Z['y_fus'];yaw=Z['yaw']
mx=median_filter(x,21,mode='nearest');my=median_filter(y,21,mode='nearest')
cons=np.hypot(x-mx,y-my)<0.15
g=(inl>=0.6)&(na>=15)&cons
print(f'信頼できる真値: {g.mean()*100:.0f}% のスキャン')
p=np.stack([x,y],1)[:,None];a=W[None,:-1];d=seg[None]
u=np.clip(((p-a)*d).sum(-1)/(L**2)[None],0,1);q=a+u[...,None]*d;e=np.linalg.norm(p-q,axis=-1);i=e.argmin(1);k=np.arange(len(x))
s=S0[i]+u[k,i]*L[i]
c=np.cos(yaw);sn=np.sin(yaw);dx=xf-x;dy=yf-y;along=dx*c+dy*sn;lat=-dx*sn+dy*c
ok=g&(e[k,i]<0.6)
print(' s区間  場所          n   前後中央 (25〜75%)      横中央  |誤差|>0.3')
for s0 in range(0,40,2):
    m=ok&(s>=s0)&(s<s0+2)
    if m.sum()<10: continue
    j=np.searchsorted(S0,s0+1)-1;j=min(j,len(L)-1);P=W[j]+(s0+1-S0[j])/L[j]*seg[j]
    E_=np.hypot(dx[m],dy[m])
    print(f' {s0:2d}-{s0+2:<2d} ({P[0]:4.1f},{P[1]:4.1f}) {m.sum():5d}  {np.median(along[m]):+6.2f} ({np.percentile(along[m],25):+5.2f}〜{np.percentile(along[m],75):+5.2f})  {np.median(lat[m]):+6.2f}   {np.mean(E_>0.3)*100:4.0f}%')
np.savez('cmp_ok.npz',ok=ok,s=s,along=along,lat=lat)
