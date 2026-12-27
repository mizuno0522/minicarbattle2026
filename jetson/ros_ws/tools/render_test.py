#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""合成カメラの投影＋矢印ボード描画をオフライン確認し、detectorに通す。"""
import os, sys, math
ROOT = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src', 'minicar_sim', 'scripts'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'minicar_perception', 'scripts'))
import numpy as np, cv2
from course import default_course
from arrow_detector import classify_arrow_color, _DIR_NAME

W, H = 320, 240
FOV = math.radians(92.0); F = (W/2)/math.tan(FOV/2); CX, CY = W/2, H/2
PITCH = math.radians(12.0); CAMH = 0.12

course = default_course(True)
gate = None
for name, lo, hi in course.gimmicks:
    if name == 'ARROW_GATE':
        s=(lo+hi)/2*course.total_length; idx=min(int(np.searchsorted(course.cum_len,s)),len(course.center)-1)
        gate=np.array([course.center[idx][0], course.center[idx][1], 0.50])   # LED の中心の高さ (規約 p.30)
print("gate xyz:", gate)

def basis(x,y,yaw):
    z=np.array([math.cos(yaw)*math.cos(PITCH),math.sin(yaw)*math.cos(PITCH),-math.sin(PITCH)])
    xh=np.array([math.sin(yaw),-math.cos(yaw),0.0]); yh=np.cross(z,xh)
    return np.array([x,y,CAMH]),xh,yh,z
def project(pts,x,y,yaw):
    C,xh,yh,zh=basis(x,y,yaw); v=np.asarray(pts,float)-C
    zc=v@zh; safe=np.where(np.abs(zc)<1e-6,1e-6,zc)
    return np.stack([CX+F*(v@xh)/safe, CY+F*(v@yh)/safe],1), zc

def arrow_tex(d):
    tw,th=186,38; b=np.full((th,tw,3),12,np.uint8)
    col=(242,128,41) if d==1 else (242,41,107)   # 青 / 紫 (規約 p.30)
    if d==1: cv2.fillPoly(b,[np.array([[16,19],[60,3],[60,35]])],col); cv2.rectangle(b,(56,13),(tw-8,25),col,-1)
    else: cv2.fillPoly(b,[np.array([[tw-16,19],[tw-60,3],[tw-60,35]])],col); cv2.rectangle(b,(8,13),(tw-56,25),col,-1)
    return b

def render(x,y,yaw,d):
    img=np.empty((H,W,3),np.uint8)
    far=np.array([[x+500*math.cos(yaw),y+500*math.sin(yaw),0.0]]); uv,zc=project(far,x,y,yaw)
    hor=int(np.clip(uv[0,1] if zc[0]>0 else H//3,0,H))
    img[:hor]=(110,110,110); img[hor:]=(95,95,92)
    bx,by,bz=gate; hw,hh=0.93/2,0.19/2
    corners=np.array([[bx,by-hw,bz+hh],[bx,by+hw,bz+hh],[bx,by+hw,bz-hh],[bx,by-hw,bz-hh]])
    uv,zc=project(corners,x,y,yaw)
    if np.all(zc>0.05):
        dst=uv.astype(np.float32); tex=arrow_tex(d); th,tw=tex.shape[:2]
        srcp=np.array([[0,0],[tw-1,0],[tw-1,th-1],[0,th-1]],np.float32)
        Hm=cv2.getPerspectiveTransform(srcp,dst)
        wp=cv2.warpPerspective(tex,Hm,(W,H)); mk=cv2.warpPerspective(np.full((th,tw),255,np.uint8),Hm,(W,H))
        img[mk>0]=wp[mk>0]
    return img

# detectorの locate を簡易再現: 明るい細長領域 → 色相判定
def detect(img):
    roi=img[int(H*0.0):int(H*0.70)]
    hsv=cv2.cvtColor(roi,cv2.COLOR_BGR2HSV); V=hsv[:,:,2];S=hsv[:,:,1]
    bg=float(np.median(V)); th=max(55.0,bg+28.0)
    m=(((V>th)|((S>60)&(V>bg+16.8)))).astype(np.uint8)*255
    m=cv2.morphologyEx(m,cv2.MORPH_OPEN,cv2.getStructuringElement(cv2.MORPH_RECT,(3,3)))
    m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,cv2.getStructuringElement(cv2.MORPH_RECT,(9,3)))
    n,lab,st,_=cv2.connectedComponentsWithStats(m,8); best=None;bs=0
    for i in range(1,n):
        x,y,bw,bh,ar=st[i]
        if bw<26 or bh<4 or bw>roi.shape[1]*0.85: continue
        asp=bw/float(bh)
        if not(2.2<=asp<=9.0): continue
        fill=ar/float(bw*bh)
        if not(0.05<=fill<=0.80): continue
        sc=np.exp(-abs(asp-4.9)/3.0)*(0.5+0.5*min(1.0,bw/(roi.shape[1]*0.35)))
        if sc>bs: bs=sc; best=(x,y,bw,bh,(lab[y:y+bh,x:x+bw]==i).astype(np.uint8)*255)
    if best is None: return "NO SIGN"
    x,y,bw,bh,sm=best
    d,conf,_=classify_arrow_color(roi[y:y+bh,x:x+bw],sm)
    return f"{_DIR_NAME[d]} conf={conf:.2f} bbox=({bw}x{bh})"

for d,dn in [(1,'LEFT/blue'),(2,'RIGHT/purple')]:
    for dist in [2.2,1.5,0.9]:
        x=gate[0]+dist; y=gate[1]; yaw=math.pi  # gateの東, 西向き
        img=render(x,y,yaw,d)
        os.makedirs(os.path.join(ROOT, 'scratchpad'), exist_ok=True)
        cv2.imwrite(f'{ROOT}/scratchpad/cam_{dn.split("/")[0]}_{dist}.png',img)
        print(f"arrow={dn:14s} dist={dist}m -> detect: {detect(img)}")
PY = None
