from config import W
import cv2, numpy as np
d=np.load(W+'track.npz'); Gc=d['G']; masks=d['masks']
cap=cv2.VideoCapture(W+'v.mp4'); fr=[]
while True:
    ok,f=cap.read()
    if not ok: break
    fr.append(cv2.cvtColor(cv2.resize(f,None,fx=0.5,fy=0.5),cv2.COLOR_BGR2GRAY))
sift=cv2.SIFT_create(4000)
def F(t):
    m=(1-cv2.dilate(masks[t],np.ones((41,41),np.uint8)))*255
    # mask out sky/trees: dark-ish non-snow at top handled by mask of bright region
    m[fr[t]<90]=0
    return sift.detectAndCompute(fr[t],m.astype(np.uint8))
def match(A,B):  # H: B->A
    ms=cv2.BFMatcher().knnMatch(B[1],A[1],k=2)
    good=[m for m,n in (x for x in ms if len(x)==2) if m.distance<0.75*n.distance]
    if len(good)<20: return None,0
    s=np.float32([B[0][m.queryIdx].pt for m in good]); dd=np.float32([A[0][m.trainIdx].pt for m in good])
    H,inl=cv2.findHomography(s,dd,cv2.RANSAC,3.0)
    return H,int(inl.sum())
KS=list(range(0,889,30))+[888]
feats={k:F(k) for k in KS}
Gk={0:np.eye(3)}
for i,k in enumerate(KS[1:],1):
    cands=[]
    for j in KS[:i]:
        H,n=match(feats[j],feats[k])
        if H is not None and n>=40: cands.append((n,j,Gk[j]@H))
    cands.sort(key=lambda x:-x[0])
    # prefer older (less drift) keyframe if it has decent inliers
    best=max(cands,key=lambda c:(c[0]>=150, -c[1] if c[0]>=150 else c[0]))
    Gk[k]=best[2]
    print(k,'from',best[1],'inl',best[0],'| candidates',[(c[1],c[0]) for c in cands[:4]])
# fill intermediate frames with LK chain relative to previous keyframe
G=np.zeros_like(Gc)
for t in range(889):
    k=max(x for x in KS if x<=t)
    G[t]=Gk[k]@np.linalg.inv(Gc[k])@Gc[t]
np.save(W+'Gs.npy',G)
