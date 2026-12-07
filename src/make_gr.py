# Bodenhomographien auf Referenzframe 30 umrechnen (Vollauflösung)
import numpy as np
from config import W
G=np.load(W+'Gs.npy')
S=np.diag([.5,.5,1.]); Si=np.linalg.inv(S)
Gf=np.array([Si@g@S for g in G])
Gr=np.array([np.linalg.inv(Gf[30])@g for g in Gf])
np.save(W+'Gr.npy',Gr)
f=1170.; K=np.array([[f,0,540],[0,f,960],[0,0,1]])
import cv2
print('Ebenennormalen (Kontrolle):')
for t in [240,300,450,600]:
    _,Rs,Ts,Ns=cv2.decomposeHomographyMat(np.linalg.inv(Gr[t]),K)
    print(t,[np.round(n.ravel(),3).tolist() for n in Ns if n.ravel()[2]>0])
