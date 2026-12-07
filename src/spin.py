from config import W
import cv2, numpy as np
d=np.load(W+'track.npz'); R=d['R']
S=np.diag([0.5,0.5,1]); Si=np.linalg.inv(S)
c=np.array([505.,885.]); u=np.array([0.40,0.92]); u/=np.linalg.norm(u); v=np.array([u[1],-u[0]])
a,b=86.,24.
TH=np.deg2rad(np.arange(150,390,0.5))   # oversample a wider range for shifting
core=(TH>=np.deg2rad(200))&(TH<=np.deg2rad(340))
RH=np.linspace(0.55,0.9,8)
P0=np.stack([c+r*a*np.cos(TH)[:,None]*u+r*b*np.sin(TH)[:,None]*v for r in RH])  # (8,n,2)
def prof(img,H):
    P=cv2.perspectiveTransform(P0.reshape(1,-1,2).astype(np.float64),np.linalg.inv(H))[0].reshape(P0.shape).astype(np.float32)
    s=cv2.remap(img,P[...,0],P[...,1],cv2.INTER_LINEAR)
    p=s.mean(0)
    return p
cap=cv2.VideoCapture(W+'v.mp4'); t=0; profs=[]
while True:
    ok,f=cap.read()
    if not ok: break
    g=cv2.cvtColor(f,cv2.COLOR_BGR2GRAY).astype(np.float32)
    H=Si@R[t]@S
    profs.append(prof(g,H)); t+=1
profs=np.array(profs); np.save(W+'profs.npy',profs)
# shift estimation
step=0.5; maxs=int(17/step)
ci=np.where(core)[0]
dth=[0.]; q=[]
for t in range(1,len(profs)):
    A=profs[t-1][ci]; A=(A-A.mean())/(A.std()+1e-6)
    best=None
    for s in range(-maxs,maxs+1):
        B=profs[t][ci+s]; B=(B-B.mean())/(B.std()+1e-6)
        e=np.mean(A*B)
        if best is None or e>best[0]: best=(e,s)
    dth.append(best[1]*step); q.append(best[0])
dth=np.array(dth); np.save(W+'dth.npy',dth); np.save(W+'q.npy',np.array(q))
print('total deg',dth.sum(),'rev',dth.sum()/360)
for k in range(0,len(dth),30): print(k, dth[k:k+30].sum().round(1), np.round(np.mean(q[max(0,k-1):k+29]),2))
# periodicity check
A=profs[0][ci]-profs[0][ci].mean(); ac=np.correlate(A,A,'full')[len(A)-1:]
print('autocorr peaks (deg):',[i*step for i in range(5,len(ac)-1) if ac[i]>ac[i-1] and ac[i]>ac[i+1]][:4])
