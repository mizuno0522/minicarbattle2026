#!/usr/bin/env python3
"""truth_*.npz の速度を scan_truth.robust_speed で作り直し、IMU の前後加速度と突き合わせる。usage: respeed.py [npz...]"""
import numpy as np, glob, sys, scan_truth as S
for f in (sys.argv[1:] or sorted(glob.glob('truth_*.npz'))):
    d=dict(np.load(f)); t=d['t']
    if len(t)<100: continue
    V,XS,YS=S.robust_speed(t,d['x'],d['y'],d['yaw'],d['inl']); d.update(v=V,xs=XS,ys=YS); np.savez(f,**d)
    k=np.isfinite(V); dt=np.diff(t,prepend=t[0]); dt[dt>0.2]=0; vf=d['v_fus']
    a=np.gradient(V,t); ax=d['ax']; st=np.abs(vf)<0.03
    ax=ax-(np.median(ax[st]) if st.sum()>20 else 0); ks=np.ones(8)/8; axs=np.convolve(ax,ks,'same'); as_=np.convolve(np.nan_to_num(a),ks,'same')
    m=k&(np.abs(d['wz'])<0.4)&(V>0.5)
    print(f[15:21],'n',len(t),'v max %.2f p99 %.2f p95 %.2f'%(np.nanmax(V),np.nanpercentile(V,99),np.nanpercentile(V,95)),'dist %.1f (fus %.1f)'%(np.nansum(np.where(k,V,0)*dt),np.sum(vf*dt)),'corr(dv/dt, IMU ax) %.2f slope %.2f'%(np.corrcoef(as_[m],axs[m])[0,1],np.polyfit(axs[m],as_[m],1)[0]),'resid>6cm %.0f%%'%(100*np.mean(np.hypot(d['x']-XS,d['y']-YS)>0.06)))
