import sys, subprocess
from common import *
from PIL import Image, ImageDraw, ImageFont
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
FONT='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'; FONTB='/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
fnt=lambda s,b=False: ImageFont.truetype(FONTB if b else FONT,s)
BLUE=(224,125,37); ORANGE=(48,114,244); GREEN=(80,200,60); WHITE=(255,255,255); GREY=(150,150,150)  # BGR
axle,head,odo,h0=F['axle'],F['head'],F['odo'],float(F['h0'])
rev,odoD,disp,actm,odom=F['rev'],F['odo_D'],F['disp'],F['act_m'],F['odo_m']
N=len(axle); fps=60.
LIMIT=int(sys.argv[1]) if len(sys.argv)>1 else N
OUTW,OUTH=1620,1440; VW,VH=810,1440; PW=810
d=np.load(W+'track.npz'); masks=d['masks']
mos=cv2.imread(W+'mosaic.png'); mos[(mos.sum(2)==0)]=(40,40,40)
MAPH=int(CH*PW/CW)   # 1036
mapS=PW/CW
CHH=OUTH-MAPH
# ---------- chart background via matplotlib
fig=plt.figure(figsize=(PW/100,CHH/100),dpi=100); fig.patch.set_facecolor('#1e1e1e')
ax=fig.add_axes([0.1,0.2,0.78,0.66]); ax.set_facecolor('#1e1e1e')
tt=np.arange(N)/fps
ax.plot(tt,odoD,color='#f47230',lw=1.2,ls='--',alpha=0.35); ax.plot(tt,disp,color='#257de0',lw=1.2,alpha=0.35)
ax.set_xlim(0,15); ax.set_ylim(0,28); ax.grid(color='#3a3a3a',lw=0.6)
for s in ax.spines.values(): s.set_color('#555')
ax.tick_params(colors='#aaa',labelsize=8); ax.set_xlabel('Zeit [s]',color='#aaa',fontsize=9); ax.set_ylabel('Strecke [Raddurchm.]',color='#aaa',fontsize=9)
ax.axvspan(5.5,7.2,color='#333',zorder=0)
fig.canvas.draw(); chart_bg=cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba())[...,:3],cv2.COLOR_RGB2BGR).copy()
def c2px(x,y):
    p=ax.transData.transform((x,y)); return int(p[0]), int(CHH-p[1])
plt.close(fig)
# ---------- helpers
def poly_ground(img,Hi,pl,col,th,tfoot,dashed=False,maxd=4.5):
    """draw polyline of plane points on image, clipped to in-front & near"""
    if len(pl)<2: return
    q,w=proj(Hi,pl); dd=np.hypot(pl[:,0]-tfoot[0],pl[:,1]-tfoot[1])
    ok=(w>0)&(dd<maxd)&(np.abs(q).max(1)<6000)
    for i in range(len(q)-1):
        if ok[i] and ok[i+1]:
            if dashed and (i//6)%2: continue
            cv2.line(img,tuple(q[i].astype(int)),tuple(q[i+1].astype(int)),col,th,cv2.LINE_AA)
def densify(pts,n=8):
    out=[]
    for a,b in zip(pts[:-1],pts[1:]):
        for s in np.linspace(0,1,n,endpoint=False): out.append(a+(b-a)*s)
    out.append(pts[-1]); return np.array(out)
def draw_box(img,t,c,hd,col,th,dashed=False):
    pb,pt,ok=box_img(t,c,hd)
    if not ok: return None
    E=[(0,1),(1,2),(2,3),(3,0)]
    for a,b in E:
        for P in (pb,pt):
            dline(img,P[a],P[b],col,th,dashed)
    for i in range(4): dline(img,pb[i],pt[i],col,th,dashed)
    # heading arrow on ground
    hv=np.array([np.cos(hd),np.sin(hd)])
    q,_=proj(plane2img(t),np.array([c,c+1.8*Dw*hv]))
    cv2.arrowedLine(img,tuple(q[0].astype(int)),tuple(q[1].astype(int)),col,th,cv2.LINE_AA,tipLength=0.25)
    return np.vstack([pb,pt])
def dline(img,a,b,col,th,dashed):
    a=np.asarray(a,float); b=np.asarray(b,float)
    if np.abs(np.r_[a,b]).max()>8000: return
    if not dashed: cv2.line(img,tuple(a.astype(int)),tuple(b.astype(int)),col,th,cv2.LINE_AA); return
    L=np.hypot(*(b-a)); n=max(1,int(L/28))
    for i in range(n):
        if i%2: continue
        p=a+(b-a)*i/n; q2=a+(b-a)*min(1,(i+1)/n)
        cv2.line(img,tuple(p.astype(int)),tuple(q2.astype(int)),col,th,cv2.LINE_AA)
# map-grid lines in plane coords (every 2 D)
grid=[]
for X in np.arange(-18,8,2): grid.append(map2plane(np.stack([np.full(60,X),np.linspace(-7,25,60)],1)))
for Y in np.arange(-6,26,2): grid.append(map2plane(np.stack([np.linspace(-18,7,60),np.full(60,Y)],1)))
odo_end_dir=np.array([np.cos(h0),np.sin(h0)])
def phase(t):
    s=t/fps
    if s<5.5: return 'Phase 1: Räder drehen durch – Roboter steht'
    if s<7.2: return 'Phase 2: Fuß dreht den Roboter ~45° nach links'
    return 'Phase 3: Roboter fährt – mit starkem Schlupf'
# ---------- feature tracking state
lk=dict(winSize=(21,21),maxLevel=3,criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,20,0.03))
prevg=None; tracks=[]
proc=subprocess.Popen(['ffmpeg','-y','-v','error','-f','rawvideo','-pix_fmt','bgr24','-s',f'{OUTW}x{OUTH}','-r','60','-i','-',
    '-i',W+'v.mp4','-map','0:v','-map','1:a?','-c:v','libx264','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-c:a','aac','-shortest',W+'Soll_Ist_Video.mp4'],stdin=subprocess.PIPE)
cap=cv2.VideoCapture(W+'v.mp4'); t=0
cam_trail=[]
stills={60:'still_phase1',400:'still_push',600:'still_phase3',860:'still_end'}
while t<LIMIT:
    ok,fr=cap.read()
    if not ok: break
    img=fr.copy(); Hi=plane2img(t); ft=foot[t]
    # --- camera tracking features (ground)
    g=cv2.cvtColor(cv2.resize(fr,None,fx=.5,fy=.5),cv2.COLOR_BGR2GRAY)
    if prevg is not None and tracks:
        p0=np.float32([tr[-1] for tr in tracks]).reshape(-1,1,2)
        p1,st,_=cv2.calcOpticalFlowPyrLK(prevg,g,p0,None,**lk)
        nt=[]
        for tr,p,s in zip(tracks,p1.reshape(-1,2),st.ravel()):
            if s and 0<=p[0]<540 and 0<=p[1]<960: tr.append(tuple(p)); nt.append(tr[-10:])
        tracks=nt
    if t%8==0 or len(tracks)<80:
        m=(1-cv2.dilate(masks[t],np.ones((31,31),np.uint8)))*255
        for tr in tracks: cv2.circle(m,tuple(int(v) for v in tr[-1]),10,0,-1)
        newp=cv2.goodFeaturesToTrack(g,200-len(tracks) if len(tracks)<200 else 1,0.02,12,mask=m.astype(np.uint8))
        if newp is not None: tracks+= [[tuple(p)] for p in newp.reshape(-1,2)]
    prevg=g
    ov=img.copy()
    for tr in tracks:
        pts=(np.array(tr)*2).astype(np.int32)
        if len(pts)>1: cv2.polylines(ov,[pts],False,GREEN,2,cv2.LINE_AA)
        cv2.circle(ov,tuple(pts[-1]),4,GREEN,-1,cv2.LINE_AA)
    # ground grid
    for gl in grid: poly_ground(ov,Hi,gl,(90,80,70),2,ft,maxd=3.5)
    img=cv2.addWeighted(ov,0.55,img,0.45,0)
    # --- trails on ground
    act_tr=axle[:t+1:3] if t>0 else axle[:1]
    odo_line=densify(np.array([odo[0],odo[t]]),40) if t>0 else odo[:1]
    poly_ground(img,Hi,odo_line,ORANGE,6,ft,dashed=True,maxd=8)
    poly_ground(img,Hi,np.vstack([act_tr,axle[t:t+1]]),BLUE,6,ft,maxd=8)
    # deviation connector
    poly_ground(img,Hi,densify(np.array([axle[t],odo[t]]),30),(200,200,200),2,ft,dashed=True,maxd=8)
    # boxes
    draw_box(img,t,axle[t],head[t],BLUE,4)
    gb=draw_box(img,t,odo[t],h0,ORANGE,4,dashed=True)
    # off-screen indicator for Soll ghost
    q,w=proj(Hi,odo[t:t+1]); q=q[0]
    inside=w[0]>0 and 0<=q[0]<1080 and 0<=q[1]<1920
    if not inside:
        ca=np.array([540,960.])
        dvec=(q-ca) if w[0]>0 else -(q-ca)
        dvec=dvec/ (np.linalg.norm(dvec)+1e-9)
        sc=min(abs((480)/ (dvec[0]+1e-9)),abs(880/(dvec[1]+1e-9)))
        tip=ca+dvec*sc; base=tip-dvec*90
        cv2.arrowedLine(img,tuple(base.astype(int)),tuple(tip.astype(int)),ORANGE,8,cv2.LINE_AA,tipLength=0.4)
    # --- downscale video part
    vid=cv2.resize(img,(VW,VH),interpolation=cv2.INTER_AREA)
    # --- map panel
    mp=mos.copy()
    # camera view polygon
    border=np.array([[x,1919] for x in np.linspace(0,1079,10)]+[[1079,y] for y in np.linspace(1919,0,20)]+[[x,0] for x in np.linspace(1079,0,10)]+[[0,y] for y in np.linspace(0,1919,20)],float)
    pp,ww=proj(T@Gr[t],border)
    keep=ww>0; pp=pp[keep]
    if len(pp)>3:
        vv=pp-ft; dd=np.linalg.norm(vv,axis=1,keepdims=True); pp=np.where(dd>3.0,ft+vv/dd*3.0,pp)
        cpoly=proj(Mplane2can,pp)[0].astype(np.int32)
        lay=mp.copy(); cv2.fillPoly(lay,[cpoly],(40,200,255)); mp=cv2.addWeighted(lay,0.22,mp,0.78,0)
        cv2.polylines(mp,[cpoly],True,(40,200,255),2,cv2.LINE_AA)
    cam_trail.append(proj(Mplane2can,ft[None])[0][0])
    ctr=np.array(cam_trail).astype(np.int32)
    cv2.polylines(mp,[ctr],False,(200,200,200),2,cv2.LINE_AA)
    cp=tuple(ctr[-1]); cv2.circle(mp,cp,9,(40,40,40),-1,cv2.LINE_AA); cv2.circle(mp,cp,9,(230,230,230),2,cv2.LINE_AA)
    # Soll / Ist on map
    oc=map2can(odom[:t+1]).astype(np.int32); ac=map2can(actm[:t+1]).astype(np.int32)
    for i in range(0,len(oc)-1,1):
        if (i//12)%2==0: cv2.line(mp,tuple(oc[i]),tuple(oc[i+1]),ORANGE,4,cv2.LINE_AA)
    cv2.polylines(mp,[ac],False,BLUE,4,cv2.LINE_AA)
    cv2.line(mp,tuple(oc[-1]),tuple(ac[-1]),(200,200,200),1,cv2.LINE_AA)
    def mapbox(cm,hmap,col,dashed):
        h=np.array([np.cos(hmap),np.sin(hmap)]); l=np.array([-h[1],h[0]])
        pts=np.array([cm+RF*h+RW/2*l,cm+RF*h-RW/2*l,cm-RB*h-RW/2*l,cm-RB*h+RW/2*l]); c=map2can(pts)
        for i in range(4): dline(mp,c[i],c[(i+1)%4],col,3,dashed)
        a=map2can(np.array([cm,cm+1.8*h])).astype(int); cv2.arrowedLine(mp,tuple(a[0]),tuple(a[1]),col,3,cv2.LINE_AA,tipLength=0.3)
    mapbox(actm[t],-head[t],BLUE,False); mapbox(odom[t],-h0,ORANGE,True)
    mpr=cv2.resize(mp,(PW,MAPH),interpolation=cv2.INTER_AREA)
    # --- chart
    ch=chart_bg.copy(); s=t/fps
    x0,_=c2px(s,0); _,ytop=c2px(0,28); _,ybot=c2px(0,0)
    cv2.line(ch,(x0,ytop),(x0,ybot),(180,180,180),1,cv2.LINE_AA)
    po=np.array([c2px(a,b) for a,b in zip(tt[:t+1:4],odoD[:t+1:4])]+[c2px(s,odoD[t])],np.int32)
    pa=np.array([c2px(a,b) for a,b in zip(tt[:t+1:4],disp[:t+1:4])]+[c2px(s,disp[t])],np.int32)
    cv2.polylines(ch,[po],False,ORANGE,3,cv2.LINE_AA); cv2.polylines(ch,[pa],False,BLUE,3,cv2.LINE_AA)
    cv2.circle(ch,tuple(po[-1]),6,ORANGE,-1,cv2.LINE_AA); cv2.circle(ch,tuple(pa[-1]),6,BLUE,-1,cv2.LINE_AA)
    # --- compose
    out=np.zeros((OUTH,OUTW,3),np.uint8); out[:,:VW]=vid; out[:MAPH,VW:]=mpr; out[MAPH:,VW:]=ch
    # --- text via PIL
    pil=Image.fromarray(cv2.cvtColor(out,cv2.COLOR_BGR2RGB)); dr=ImageDraw.Draw(pil,'RGBA')
    # HUD box on video
    dr.rounded_rectangle([14,14,470,262],12,fill=(20,20,20,190))
    dr.text((30,24),f't = {s:.2f} s'.replace('.',','),font=fnt(24,True),fill=(255,255,255))
    dev=np.hypot(*(actm[t]-odom[t])); slip=(1-disp[t]/odoD[t])*100 if odoD[t]>0.5 else 0
    rows=[('Radumdrehungen',f'{rev[t]:.2f}',(230,230,230)),('Soll (Odometrie)',f'{odoD[t]:.1f}',(244,114,48)),('Ist (Video)',f'{disp[t]:.1f}',(37,125,224)),
          ('Abweichung',f'{dev:.1f}',(230,230,230)),('Schlupf gesamt',f'{slip:.0f} %',(230,230,230))]
    for i,(a,b,c) in enumerate(rows):
        y=60+30*i; dr.text((30,y),a,font=fnt(20),fill=c)
        dr.text((320,y),b.replace('.',','),font=fnt(20,True),fill=c,anchor='ra')
    dr.text((30,216),'Einheit: Raddurchmesser',font=fnt(15),fill=(170,170,170))
    # wheel icon
    cx,cy,R=400,140,52; ang=rev[t]*2*np.pi
    dr.ellipse([cx-R,cy-R,cx+R,cy+R],outline=(220,220,220,255),width=5)
    for k in range(11):
        a=ang+k*2*np.pi/11; dr.line([cx,cy,cx+(R-6)*np.cos(a),cy+(R-6)*np.sin(a)],fill=(200,200,200,255),width=3)
    dr.line([cx,cy,cx+(R-6)*np.cos(ang),cy+(R-6)*np.sin(ang)],fill=(244,114,48,255),width=5)
    dr.ellipse([cx-7,cy-7,cx+7,cy+7],fill=(220,220,220,255))
    # phase + legend on video bottom
    dr.rounded_rectangle([14,VH-150,VW-14,VH-14],12,fill=(20,20,20,190))
    dr.text((30,VH-140),phase(t),font=fnt(20,True),fill=(255,255,255))
    yy=VH-100
    dr.line([30,yy+10,80,yy+10],fill=(37,125,224),width=5); dr.text((90,yy),'Ist: gemessene Bahn + Roboter',font=fnt(17),fill=(230,230,230))
    for xx in range(30,80,16): dr.line([xx,yy+46,xx+9,yy+46],fill=(244,114,48),width=5)
    dr.text((90,yy+36),'Soll: Position laut Odometrie (Geist)',font=fnt(17),fill=(230,230,230))
    dr.ellipse([470,yy+4,480,yy+14],fill=(60,200,80)); dr.text((490,yy),'Kamera-Tracking (Bodenpunkte)',font=fnt(17),fill=(230,230,230))
    dr.text((490,yy+36),'Raster: 2 Raddurchmesser',font=fnt(17),fill=(230,230,230))
    # map title & legend
    dr.rounded_rectangle([VW+12,12,VW+500,88],10,fill=(20,20,20,200))
    dr.text((VW+24,18),'Draufsicht (aus Video zusammengesetzt)',font=fnt(18,True),fill=(255,255,255))
    dr.text((VW+24,48),'○ Kamera   gelb: Kamera-Sichtfeld   grau: Kamerapfad',font=fnt(15),fill=(210,210,210))
    dr.text((VW+20,MAPH+8),'Strecke über die Zeit',font=fnt(17,True),fill=(255,255,255))
    pil.paste(Image.fromarray(np.zeros((1,1,3),np.uint8)),(0,0)) if False else None
    out=cv2.cvtColor(np.asarray(pil),cv2.COLOR_RGB2BGR)
    proc.stdin.write(out.tobytes())
    if t in stills: cv2.imwrite(W+stills[t]+'.png',out)
    t+=1
proc.stdin.close(); proc.wait(); print('done',t)
