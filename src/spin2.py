from config import W
import numpy as np
from scipy.ndimage import uniform_filter1d
p=np.load(W+'profs.npy')   # (T, n) n over 150..390 step .5
step=0.5; th=np.arange(150,390,step)
hp=p-uniform_filter1d(p,15,axis=0)          # temporal high-pass
hp=hp-uniform_filter1d(hp,int(60/step),axis=1)  # remove slow angular trend
ci=np.where((th>=200)&(th<=340))[0]
T=len(p)
# 1) temporal frequency of spoke passage per window
win=60; fs=60.
freqs=[]
for t0 in range(0,T-win,10):
    seg=hp[t0:t0+win][:,ci]
    seg=seg*np.hanning(win)[:,None]
    F=np.abs(np.fft.rfft(seg,n=512,axis=0)).mean(1)
    fr=np.fft.rfftfreq(512,1/fs)
    m=fr>2
    freqs.append((t0+win/2, fr[m][np.argmax(F[m])]))
freqs=np.array(freqs)
# 2) angular shift per frame on high-passed profiles
maxs=int(20/step); d=[0.]; qs=[0.]
for t in range(1,T):
    A=hp[t-1][ci]; A=(A-A.mean())/(A.std()+1e-6)
    sc=[]
    for s in range(-maxs,maxs+1):
        B=hp[t][ci+s]; B=(B-B.mean())/(B.std()+1e-6); sc.append(np.mean(A*B))
    sc=np.array(sc); k=np.argmax(sc); d.append((k-maxs)*step); qs.append(sc[k])
d=np.array(d); qs=np.array(qs)
np.savez(W+'spin2.npz',freqs=freqs,d=d,qs=qs)
for t0,f in freqs[::3]:
    t=int(t0); seg=d[max(0,t-30):t+30]
    print(f"t={t0/60:5.2f}s f_spoke={f:5.1f}Hz  median dθ={np.median(seg):5.1f}°/fr  -> spokes N≈{360*f/ (np.median(seg)*60+1e-9):5.1f}  q={qs[max(0,t-30):t+30].mean():.2f}")
