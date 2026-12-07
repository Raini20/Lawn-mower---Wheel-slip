# Parallaxe-Faktor k (Höhe STOP-Knopf) und Achs-Offset aus manuell markierten Radaufstandspunkten
import numpy as np
from config import W
P=np.load(W+'topT.npz'); Gr=np.load(W+'Gr.npy'); d=np.load(W+'pose_raw.npz')
T=P['T']; foot,stop,ang=d['foot'].copy(),d['stop'],d['ang']
# Radaufstandspunkt des linken Hinterrads (Pixel, Vollauflösung), manuell aus dem Video abgelesen
Wpts={30:(528,1083),120:(540,1120),240:(480,1112),300:(535,1500),480:(670,1215)}
idx=np.arange(len(foot))
for j in range(2):
    ok=~np.isnan(foot[:,j]); foot[:,j]=np.interp(idx,idx[ok],foot[ok,j])
def top(p,t):
    q=T@Gr[t]@np.array([p[0],p[1],1.]); return q[:2]/q[2]
A=[];b=[]
for t,p in Wpts.items():
    w=top(p,t); F=foot[t]; S=stop[t]; c,s=np.cos(ang[t]),np.sin(ang[t]); Rm=np.array([[c,-s],[s,c]])
    for r in range(2): A.append([(S-F)[r],Rm[r,0],Rm[r,1]]); b.append((w-F)[r])
x,res,_,_=np.linalg.lstsq(np.array(A),np.array(b),rcond=None)
print('k =',1/x[0],' Offset (quer, längs) =',x[1:],' -> in final.py eintragen')
