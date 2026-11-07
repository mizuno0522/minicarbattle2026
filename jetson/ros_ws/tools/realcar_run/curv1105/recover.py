"""壊れた rosbag2 sqlite を B-tree の葉ページから直接読み、topics と messages を取り出す。
usage: recover.py <db3> <out.npz-prefix> <t0_ns> <t1_ns> topic1 topic2 ..."""
import sys, mmap, struct, pickle
fn=sys.argv[1]; out=sys.argv[2]; T0=int(sys.argv[3]); T1=int(sys.argv[4]); want=sys.argv[5:]
f=open(fn,'rb'); mm=mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ)
PS=struct.unpack('>H',mm[16:18])[0]; U=PS-mm[20]; N=len(mm)//PS
def varint(b,o):
    v=0
    for i in range(9):
        c=b[o+i]
        if i==8: return (v<<8)|c, o+9
        v=(v<<7)|(c&0x7f)
        if c<0x80: return v,o+i+1
def payload(pg,off):
    P,o=varint(mm,off); rid,o=varint(mm,o)
    X=U-35
    if P<=X: return rid, mm[o:o+P], P
    M=((U-12)*32//255)-23; K=M+((P-M)%(U-4)); L=K if K<=X else M
    data=bytearray(mm[o:o+L]); nxt=struct.unpack('>I',mm[o+L:o+L+4])[0]
    hops=0
    while len(data)<P and nxt and nxt<=N and hops<100000:
        b=(nxt-1)*PS; nxt=struct.unpack('>I',mm[b:b+4])[0]
        data+=mm[b+4:b+4+min(U-4,P-len(data))]; hops+=1
    return rid, bytes(data), P
def record(p):
    h,o=varint(p,0); types=[]
    while o<h: t,o=varint(p,o); types.append(t)
    vals=[]; o=h
    for t in types:
        if t==0: vals.append(None)
        elif 1<=t<=6:
            n=[0,1,2,3,4,6,8][t]; vals.append(int.from_bytes(p[o:o+n],'big',signed=True)); o+=n
        elif t==7: vals.append(struct.unpack('>d',p[o:o+8])[0]); o+=8
        elif t in(8,9): vals.append(t-8)
        elif t>=12:
            n=(t-12)//2; vals.append(p[o:o+n] if t%2==0 else p[o:o+n].decode('utf8','replace')); o+=n
    return types,vals
topics={}; msgs=[]
# 1 回目: topics (文字列 3 つ以上で名前が / で始まる行)
cand=[]
for pg in range(1,N+1):
    b=(pg-1)*PS; hb=b+(100 if pg==1 else 0)
    if mm[hb]!=0x0D: continue
    nc=struct.unpack('>H',mm[hb+3:hb+5])[0]
    for i in range(nc):
        cp=struct.unpack('>H',mm[hb+8+2*i:hb+10+2*i])[0]
        if cp<8 or cp>=PS: continue
        try:
            rid,p,P=payload(pg,b+cp)
            if len(p)<P: continue
            ty,v=record(p)
        except Exception: continue
        if len(v)>=4 and isinstance(v[1],str) and v[1].startswith('/') and isinstance(v[2],str):
            topics[rid]=(v[1],v[2])
        elif len(v)==4 and isinstance(v[1],int) and isinstance(v[2],int) and isinstance(v[3],bytes):
            cand.append((v[2],v[1],rid,v[3]) if T0<=v[2]<=T1 else None)
            if cand[-1] is None: cand.pop()
print('topics',topics,file=sys.stderr)
ids={k for k,(n,t) in topics.items() if n in want}
sel={}
for ts,tid,rid,d in cand:
    if tid in ids: sel[(tid,ts)]=d
res={topics[tid][0]:[] for tid in ids}
for (tid,ts),d in sorted(sel.items(),key=lambda x:x[0][1]): res[topics[tid][0]].append((ts,d))
for k in res: print(k,len(res[k]),file=sys.stderr)
pickle.dump({'topics':topics,'msgs':res},open(out,'wb'))
