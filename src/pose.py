from config import W
import numpy as np, cv2
Gr=np.load(W+'Gr.npy'); P=np.load(W+'topT.npz')
T,K,n,e1,e2=P['T'],P['K'],P['n'],P['e1'],P['e2']
N=len(Gr)
# camera centers via decomposition
cams=np.full((N,3),np.nan)
for t in range(N):
    if t==30: cams[t]=[0,0,0]; continue
    H=np.linalg.inv(Gr[t])  # 30->t
    _,Rs,Ts,Ns=cv2.decomposeHomographyMat(H,K)
    best=None
    for R,Tt,Nn in zip(Rs,Ts,Ns):
        s=float(Nn.ravel()@n)
        if best is None or s>best[0]: best=(s,R,Tt.ravel())
    s,R,Tt=best
    if s<0.9: continue
    cams[t]=-R.T@Tt
foot=np.stack([cams@e1,cams@e2],1); height=1-cams@n
# STOP button
cap=cv2.VideoCapture(W+'v.mp4'); t=0; stop=np.full((N,2),np.nan); ang=np.full(N,np.nan); area=np.zeros(N)
while True:
    ok,fr=cap.read()
    if not ok: break
    hsv=cv2.cvtColor(fr,cv2.COLOR_BGR2HSV)
    m=(((hsv[...,0]<8)|(hsv[...,0]>170))&(hsv[...,1]>110)&(hsv[...,2]>70)).astype(np.uint8)
    m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((9,9),np.uint8))
    k,lab,st,cen=cv2.connectedComponentsWithStats(m)
    if k>1:
        i=1+np.argmax(st[1:,4]); area[t]=st[i,4]
        if st[i,4]>400:
            ys,xs=np.nonzero(lab==i)
            pts=np.stack([xs,ys],1).astype(np.float64)
            Hp=T@Gr[t]
            q=cv2.perspectiveTransform(pts[None],Hp)[0]
            stop[t]=q.mean(0)
            c=np.cov((q-q.mean(0)).T); w,v=np.linalg.eigh(c); ang[t]=np.arctan2(v[1,1],v[0,1])
    t+=1
np.savez(W+'pose_raw.npz',foot=foot,height=height,stop=stop,ang=ang,area=area)
for t in range(0,N,30): print(t, np.round(foot[t],2), np.round(height[t],2), np.round(stop[t],3), np.round(np.degrees(ang[t]),1), area[t])
