# Final per-frame data in plane coords (unit = camera-30 height) and map coords (unit = wheel diameter)
import numpy as np
from scipy.ndimage import median_filter
from scipy.signal import savgol_filter
from config import W
d=np.load(W+'pose_raw.npz'); foot,height,stop,ang,area=[d[k].copy() for k in ['foot','height','stop','ang','area']]
N=len(stop); idx=np.arange(N); fps=60.
for j in range(2):
    ok=~np.isnan(foot[:,j]); foot[:,j]=np.interp(idx,idx[ok],foot[ok,j])
ok=~np.isnan(height); height=np.interp(idx,idx[ok],height[ok])
foot=np.stack([savgol_filter(foot[:,j],61,2) for j in range(2)],1); height=savgol_filter(height,61,2)
k=1.1743; o_long=-0.1145; Dw=0.18; NSP=11
good=(~np.isnan(stop[:,0]))&(area>600)
S=np.stack([np.interp(idx,idx[good],stop[good,j]) for j in range(2)],1)
A=np.unwrap(np.interp(idx,idx[good],np.unwrap(ang[good])))
Gp=foot+(S-foot)/k
c,s=np.cos(A),np.sin(A)
axle=Gp+np.stack([-s*o_long, c*o_long],1)
axle=np.stack([savgol_filter(median_filter(axle[:,j],15,mode='nearest'),31,2) for j in range(2)],1)
head=savgol_filter(median_filter(A+np.pi/2,15,mode='nearest'),31,2)   # plane-frame heading angle
axle[:40]=np.median(axle[40:300],0); head[:40]=head[40]
# odometry
sp=np.load(W+'spin2.npz'); fr=sp['freqs']; tc=fr[:,0]; f=fr[:,1].copy()
ref=np.median(f[(tc>540)&(tc<750)]); f[tc>780]=ref
fs=np.interp(idx,tc,f)
rev=np.concatenate([[0],np.cumsum(fs[1:])/fps/NSP])
odo_D=rev*np.pi                 # wheel diameters
h0=np.median(head[40:240])
p0=np.median(axle[40:300],0)
u0=np.array([np.cos(h0),np.sin(h0)])
odo=p0+np.outer(odo_D*Dw,u0)    # plane coords
# map coords (D units): X=(px-p0x)/Dw, Y=-(py-p0y)/Dw
def tomap(p): p=np.atleast_2d(p); return np.stack([(p[:,0]-p0[0])/Dw,-(p[:,1]-p0[1])/Dw],1)
act_m=tomap(axle); odo_m=tomap(odo)
disp=np.hypot(*act_m.T)
np.savez(W+'final.npz',axle=axle,head=head,odo=odo,h0=h0,p0=p0,Dw=Dw,k=k,foot=foot,height=height,rev=rev,fs=fs,
         odo_D=odo_D,act_m=act_m,odo_m=odo_m,disp=disp,ref=ref,NSP=NSP,S=S,Gp=Gp)
print('revs',rev[-1],'odo',odo_D[-1],'disp',disp[-1],'dev',np.hypot(*(act_m[-1]-odo_m[-1])))
print('heading change deg',np.degrees(head[-1]-h0))
print('phase B slip: actual',disp[-1]-disp[450],'odo',odo_D[-1]-odo_D[450])
