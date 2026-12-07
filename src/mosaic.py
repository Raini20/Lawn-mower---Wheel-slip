import sys
from common import *
d=np.load(W+'track.npz'); masks=d['masks']
foot=F['foot']
cap=cv2.VideoCapture(W+'v.mp4'); t=0
acc=np.zeros((CH,CW,3),np.uint8); best=np.zeros((CH,CW),np.float32)
# canvas plane coords grid
ys,xs=np.mgrid[0:CH,0:CW]
inv=np.linalg.inv(Mplane2can)
pc=np.stack([xs.ravel(),ys.ravel(),np.ones(xs.size)],1)@inv.T; pc=(pc[:,:2]/pc[:,2:3]).reshape(CH,CW,2)
while True:
    ok,fr=cap.read()
    if not ok: break
    if t>=30 and t%3==0:
        g=cv2.cvtColor(cv2.resize(fr,None,fx=.5,fy=.5),cv2.COLOR_BGR2GRAY)
        dk=(g<75).astype(np.uint8); n,lab,st,_=cv2.connectedComponentsWithStats(dk)
        big=np.isin(lab,1+np.where(st[1:,4]>1500)[0]).astype(np.uint8)
        big=cv2.resize(cv2.dilate(big,np.ones((25,25),np.uint8)),(1080,1920),interpolation=cv2.INTER_NEAREST)
        hsv=cv2.cvtColor(fr,cv2.COLOR_BGR2HSV)
        # exclude non-snow top (trees/fence): low brightness or saturated large regions handled by big; also top rows
        valid=((1-big)*255).astype(np.uint8)
        pb,pt,okb=box_img(t,F['axle'][t],F['head'][t])
        if okb:
            hull=cv2.convexHull(np.vstack([pb,pt]).astype(np.int32))
            rm=np.zeros_like(valid); cv2.fillConvexPoly(rm,hull,255); rm=cv2.dilate(rm,np.ones((61,61),np.uint8)); valid[rm>0]=0
        valid[:60]=0; valid[-10:]=0; valid[:,:10]=0; valid[:,-10:]=0
        Hc=img2can(t)
        wimg=cv2.warpPerspective(fr,Hc,(CW,CH),flags=cv2.INTER_LINEAR)
        wval=cv2.warpPerspective(valid,Hc,(CW,CH),flags=cv2.INTER_NEAREST)
        # camera-facing check: ground points must be in front
        dist=np.hypot(pc[...,0]-foot[t,0],pc[...,1]-foot[t,1])
        w=np.where(wval>0,1.0/(0.2+dist),0).astype(np.float32)
        upd=w>best*1.02
        acc[upd]=wimg[upd]; best[upd]=w[upd]
    t+=1
lab=cv2.cvtColor(acc,cv2.COLOR_BGR2LAB); L=lab[...,0]
L=cv2.createCLAHE(3.0,(8,8)).apply(L); L=np.clip((L.astype(np.float32)-40)*0.85+30,0,255).astype(np.uint8); lab[...,0]=L
acc2=cv2.cvtColor(lab,cv2.COLOR_LAB2BGR); acc2[best==0]=(40,40,40)
cv2.imwrite(W+'mosaic.png',acc2); np.save(W+'mosaic_w.npy',best)
print(acc.shape,(best>0).mean())
