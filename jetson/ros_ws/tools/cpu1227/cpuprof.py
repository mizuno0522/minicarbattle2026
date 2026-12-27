"""own の ROS プロセスの CPU (1 コア=100%) と文脈切替を t0..t1 秒の窓で測る: cpuprof.py <待ち s> <窓 s> <出力>"""
import os,sys,time,json,re,glob
HZ=os.sysconf('SC_CLK_TCK')
def snap():
    r={}
    for p in os.listdir('/proc'):
        if not p.isdigit(): continue
        try:
            c=open(f'/proc/{p}/cmdline').read().replace('\0',' '); s=open(f'/proc/{p}/stat').read().rsplit(')',1)[1].split()
            st=open(f'/proc/{p}/status').read()
        except OSError: continue
        if 'cpuprof' in c: continue
        n=re.findall(r'([\w-]+\.py|ros2 bag|ros2 launch|[\w]+_node|claude|Xorg|gnome-shell|firefox|x11vnc|robot_state_publisher)',c)
        cs=sum(int(x) for x in re.findall(r'ctxt_switches:\s+(\d+)',st))
        r[int(p)]=((n[0] if n else c[:30] or 'kernel'),int(s[11]),int(s[12]),cs,int(s[17]))
    return r
def tis():
    r={}
    for p in glob.glob('/sys/devices/system/cpu/cpufreq/policy*'):
        n=len(open(p+'/affected_cpus').read().split())
        for l in open(p+'/stats/time_in_state'): f,t=l.split(); r[(p,int(f),n)]=int(t)
    return r
def mhz(a,b):
    w=sum((b[k]-a[k])*k[2] for k in b); return sum((b[k]-a[k])*k[1]*k[2] for k in b)/w/1000
time.sleep(float(sys.argv[1])); f0=tis(); tot0=[int(x) for x in open('/proc/stat').readline().split()[1:]]; a=snap(); t=time.time(); time.sleep(float(sys.argv[2])); b=snap(); dt=time.time()-t; F=mhz(f0,tis())
tot1=[int(x) for x in open('/proc/stat').readline().split()[1:]]; d=[y-x for x,y in zip(tot0,tot1)]
rows={}
for p,v in b.items():
    if p in a:
        u=(v[1]-a[p][1])/HZ/dt*100; s=(v[2]-a[p][2])/HZ/dt*100; c=(v[3]-a[p][3])/dt
        o=rows.setdefault(v[0],[0,0,0,0]); o[0]+=u;o[1]+=s;o[2]+=c;o[3]=max(o[3],v[4])
with open(sys.argv[3],'w') as f:
    print(f'全体 使用 {600*(1-d[3]/sum(d)):.0f}% / 600%  平均クロック {F:.0f} MHz  → 1728 MHz 換算 {600*(1-d[3]/sum(d))*F/1728:.0f}%',file=f)
    for n,v in sorted(rows.items(),key=lambda x:-x[1][0]-x[1][1])[:28]: print(f'{n:28s} 換算{(v[0]+v[1])*F/1728:6.1f} 計{v[0]+v[1]:6.1f}  user{v[0]:6.1f} sys{v[1]:5.1f}  切替{v[2]:6.0f}/s  スレッド{v[3]}',file=f)
