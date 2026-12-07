from config import W
import numpy as np, cv2, sys
Gr=np.load(W+'Gr.npy')
f=1170.; K=np.array([[f,0,540],[0,f,960],[0,0,1]])
n=np.array([0.0,0.669,0.738]); n/=np.linalg.norm(n)
x=np.array([1.,0,0]); e1=x-(x@n)*n; e1/=np.linalg.norm(e1); e2=np.cross(n,e1)
T=np.vstack([e1,e2,n])@np.linalg.inv(K)
def toplane(p,t=30):
    H=T@Gr[t]; q=H@np.array([p[0],p[1],1.]); return q[:2]/q[2]
c=toplane((650,1060))
PX=500.; WC=1000
A=np.array([[PX,0,WC/2-PX*c[0]],[0,PX,WC/2-PX*c[1]],[0,0,1]])
np.savez(W+'topT.npz',T=T,A=A,K=K,n=n,e1=e1,e2=e2)
if __name__=='__main__' and len(sys.argv)>1:
    want=[int(v) for v in sys.argv[1].split(',')]
    cap=cv2.VideoCapture(W+'v.mp4'); t=0; out=[]
    while True:
        ok,fr=cap.read()
        if not ok: break
        if t in want:
            Wt=A@T@Gr[t]
            im=cv2.warpPerspective(fr,Wt,(WC,WC),flags=cv2.INTER_LINEAR)
            for g in range(0,WC,50):
                col=(0,0,255) if g%100==0 else (255,170,0)
                cv2.line(im,(g,0),(g,WC),col,1); cv2.line(im,(0,g),(WC,g),col,1)
                if g%100==0: cv2.putText(im,str(g),(g+2,14),0,0.45,(0,0,255),1); cv2.putText(im,str(g),(2,g-3),0,0.45,(0,0,255),1)
            cv2.putText(im,'t=%d'%t,(10,WC-15),0,1,(0,0,255),2)
            cv2.imwrite(W+'top_%d.png'%t,im)
        t+=1
