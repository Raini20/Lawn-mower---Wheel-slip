from config import W
import cv2, numpy as np, sys
cap=cv2.VideoCapture(sys.argv[1])
frames=[]
while True:
    ok,f=cap.read()
    if not ok: break
    frames.append(cv2.resize(f,None,fx=0.5,fy=0.5))
print(len(frames))
S=1.0
def gray(f): return cv2.cvtColor(cv2.resize(f,None,fx=S,fy=S),cv2.COLOR_BGR2GRAY)
def darkmask(g):
    m=(g<70).astype(np.uint8)
    m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((5,5),np.uint8))
    n,lab,st,_=cv2.connectedComponentsWithStats(m)
    if n<2: return m*0
    i=1+np.argmax(st[1:,4])
    return (lab==i).astype(np.uint8)
G=[np.eye(3)]   # frame t -> frame 0 (ground)
R=[np.eye(3)]   # frame t -> frame 0 (robot body)
prev=gray(frames[0]); pm=darkmask(prev)
masks=[pm]
lk=dict(winSize=(21,21),maxLevel=4,criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,30,0.01))
info=[]
for t in range(1,len(frames)):
    cur=gray(frames[t]); cm=darkmask(cur); masks.append(cm)
    dil=cv2.dilate(pm,np.ones((31,31),np.uint8))
    # ground
    gm=(1-dil).astype(np.uint8)*255
    gm[:20,:]=0
    p0=cv2.goodFeaturesToTrack(prev,1500,0.01,8,mask=gm)
    p1,st,_=cv2.calcOpticalFlowPyrLK(prev,cur,p0,None,**lk)
    ok=st.ravel()==1
    H,inl=cv2.findHomography(p1[ok],p0[ok],cv2.RANSAC,2.0)
    G.append(G[-1]@H)
    ng=inl.sum()
    # robot
    er=cv2.erode(pm,np.ones((5,5),np.uint8))*255
    q0=cv2.goodFeaturesToTrack(prev,600,0.005,5,mask=er)
    nr=0
    if q0 is not None and len(q0)>8:
        q1,st,_=cv2.calcOpticalFlowPyrLK(prev,cur,q0,None,**lk)
        ok=st.ravel()==1
        Hr,inl=cv2.findHomography(q1[ok],q0[ok],cv2.RANSAC,1.5)
        nr=inl.sum()
    else: Hr=H
    R.append(R[-1]@Hr)
    info.append((t,int(ng),int(nr)))
    prev,pm=cur,cm
np.savez(W+'track.npz',G=np.array(G),R=np.array(R),masks=np.array(masks),info=np.array(info))
for i in info[::30]: print(i)
