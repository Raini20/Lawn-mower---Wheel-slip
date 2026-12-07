import numpy as np, cv2
from config import W
F=np.load(W+'final.npz'); P=np.load(W+'topT.npz'); Gr=np.load(W+'Gr.npy')
T=P['T']; K=P['K']; Dw=float(F['Dw']); p0=F['p0']
# map canvas
XMIN,XMAX,YMIN,YMAX=-18.,7.,-7.,25.
SC=32.
CW,CH=int((XMAX-XMIN)*SC),int((YMAX-YMIN)*SC)
# plane -> map(D) -> canvas
Mplane2map=np.array([[1/Dw,0,-p0[0]/Dw],[0,-1/Dw,p0[1]/Dw],[0,0,1]])
Mmap2can=np.array([[SC,0,-XMIN*SC],[0,-SC,YMAX*SC],[0,0,1]])
Mplane2can=Mmap2can@Mplane2map
def img2plane(t): return T@Gr[t]
def img2can(t): return Mplane2can@T@Gr[t]
def plane2img(t): return np.linalg.inv(T@Gr[t])
def map2plane(m):
    m=np.atleast_2d(m); return np.stack([p0[0]+m[:,0]*Dw, p0[1]-m[:,1]*Dw],1)
def map2can(m):
    m=np.atleast_2d(m); return np.stack([(m[:,0]-XMIN)*SC,(YMAX-m[:,1])*SC],1)
def proj(H,pts):
    pts=np.atleast_2d(np.asarray(pts,float)); h=np.c_[pts,np.ones(len(pts))]@H.T
    return h[:,:2]/h[:,2:3], h[:,2]
foot=F['foot']; height=F['height']; kpar=float(F['k'])
RW,RF,RB,RH=2.15,2.6,0.15,0.95   # robot box in D: width, front, back, height
def box_plane(center_plane, heading):
    """8 corners as ground-equivalent plane points (bottom 4, top 4) for frame-independent use: returns bottom corners and helper"""
    h=np.array([np.cos(heading),np.sin(heading)]); l=np.array([-h[1],h[0]])
    c=center_plane-0.2*Dw*l; w=RW/2*Dw; f=RF*Dw; b=RB*Dw
    return np.array([c+f*h+w*l,c+f*h-w*l,c-b*h-w*l,c-b*h+w*l])
def lift(t,pts,hD):
    """ground-equivalent plane position of points at height hD (wheel diameters) above ground pts, seen from camera t"""
    Ht=height[t]; hh=hD*Dw; kk=Ht/max(Ht-hh,1e-3)
    return foot[t]+(pts-foot[t])*kk
def box_img(t,center_plane,heading):
    bot=box_plane(center_plane,heading); top=lift(t,bot,RH)
    Hi=plane2img(t)
    pb,wb=proj(Hi,bot); pt,wt=proj(Hi,top)
    return pb,pt,(wb>0).all() and (wt>0).all()
