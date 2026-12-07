from config import W
import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
F=np.load(W+'final.npz')
t=np.arange(len(F['rev']))/60.; X,Y=F['act_m'].T; Xo,Yo=F['odo_m'].T; rev=F['rev']; do=F['odo_D']; da=F['disp']
hx,hy=np.cos(F['head']),-np.sin(F['head'])
d={'h0':-F['h0'],'ref':float(F['ref'])}
BLUE='#257de0'; ORANGE='#f47230'; INK='#1f1f1f'; SEC='#6b6b6b'; GRID='#e6e6e6'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.edgecolor':'#bdbdbd','axes.labelcolor':INK,'xtick.color':SEC,'ytick.color':SEC})
fig=plt.figure(figsize=(12,7.2),dpi=150)
gs=fig.add_gridspec(1,2,width_ratios=[1.45,1],wspace=0.22)
ax=fig.add_subplot(gs[0]); ax2=fig.add_subplot(gs[1])
def robot(i,col,ls='-',alpha=1):
    h=np.array([hx[i],hy[i]]); h/=np.linalg.norm(h); l=np.array([-h[1],h[0]])
    p=np.array([X[i],Y[i]]); W=2.4; F=2.6; B=0.6
    pts=[p+F*h+W/2*l,p+F*h-W/2*l,p-B*h-W/2*l,p-B*h+W/2*l]
    ax.add_patch(Polygon(pts,closed=True,fill=False,ec=col,lw=1.2,ls=ls,alpha=alpha))
    ax.annotate('',xy=p+1.6*h,xytext=p,arrowprops=dict(arrowstyle='-|>',color=col,lw=1.2,alpha=alpha))
def robot_odo(i):
    h=np.array([np.cos(d['h0']),np.sin(d['h0'])]); l=np.array([-h[1],h[0]]); p=np.array([Xo[i],Yo[i]]); W=2.4;F=2.6;B=0.6
    pts=[p+F*h+W/2*l,p+F*h-W/2*l,p-B*h-W/2*l,p-B*h+W/2*l]
    ax.add_patch(Polygon(pts,closed=True,fill=False,ec=ORANGE,lw=1.2,ls='--'))
# 1-s connectors
for s in range(1,15):
    i=s*60
    ax.plot([X[i],Xo[i]],[Y[i],Yo[i]],color='#c8c8c8',lw=0.8,zorder=1)
ax.plot(Xo,Yo,color=ORANGE,lw=2,ls='--',label='Soll – laut Odometrie (Radumdrehungen)',zorder=3)
ax.plot(X,Y,color=BLUE,lw=2,label='Ist – aus dem Video gemessen',zorder=4)
sec=np.arange(0,15)*60
ax.scatter(Xo[sec],Yo[sec],s=22,color=ORANGE,ec='white',lw=1,zorder=5)
ax.scatter(X[sec],Y[sec],s=22,color=BLUE,ec='white',lw=1,zorder=5)
for s in [5,10,14]:
    i=s*60; ax.text(Xo[i]+0.7,Yo[i]-0.3,f'{s} s',color=SEC,fontsize=8.5)
for s in [10]:
    i=s*60; ax.text(X[i],Y[i]-1.3,f'{s} s',color=SEC,fontsize=8.5,ha='center')
robot(40,BLUE); robot(len(X)-1,BLUE); robot_odo(len(Xo)-1)
ax.scatter([0],[0],s=60,color=INK,zorder=6,marker='o')
ax.annotate('Start (t = 0 s)\nRäder drehen durch,\nRoboter steht',xy=(0,0),xytext=(1.5,-5.8),fontsize=9,color=INK,arrowprops=dict(arrowstyle='-',color=SEC,lw=0.8))
i=int(6.6*60)
ax.annotate('Fuß dreht Roboter\nca. 45° nach links\n(t ≈ 5,5–7 s)',xy=(X[i],Y[i]),xytext=(1.8,3.2),fontsize=9,color=INK,arrowprops=dict(arrowstyle='-',color=SEC,lw=0.8))
ax.annotate(f'Ende Ist (t = 14,8 s)\nca. {np.hypot(X[-1],Y[-1]):.1f} vom Start'.replace('.',','),xy=(X[-1],Y[-1]),xytext=(-18.5,-5.5),fontsize=9,color=INK,arrowprops=dict(arrowstyle='-',color=SEC,lw=0.8))
ax.annotate(f'Ende Soll (t = 14,8 s)\n{do[-1]:.1f} geradeaus'.replace('.',','),xy=(Xo[-1],Yo[-1]),xytext=(Xo[-1]+3,Yo[-1]+0.3),fontsize=9,color=INK,arrowprops=dict(arrowstyle='-',color=SEC,lw=0.8))
ax.set_aspect('equal'); ax.grid(color=GRID,lw=0.8); ax.set_axisbelow(True)
ax.set_xlim(-18,7); ax.set_ylim(-7,25)
ax.set_xlabel('x  [Raddurchmesser]'); ax.set_ylabel('y  [Raddurchmesser]')
ax.set_title('2D-Karte von oben: Soll (Odometrie) vs. Ist',loc='left',fontsize=12,color=INK,fontweight='bold')
ax.legend(loc='center left',bbox_to_anchor=(0.43,0.72),frameon=False,fontsize=9)
for s in ['top','right']: ax.spines[s].set_visible(False)
# panel 2
ax2.plot(t,do,color=ORANGE,lw=2,ls='--',label='Soll – Odometrie')
da=np.hypot(X,Y)
ax2.plot(t,da,color=BLUE,lw=2,label='Ist – Entfernung vom Start')
ax2.axvspan(5.5,7.2,color='#f2f2f2',zorder=0); ax2.text(6.35,26.5,'Fuß',ha='center',color=SEC,fontsize=8.5)
ax2.text(t[-1]+0.15,do[-1],f'{do[-1]:.1f}'.replace('.',','),color=INK,va='center',fontsize=9)
ax2.text(t[-1]+0.15,da[-1],f'{da[-1]:.1f}'.replace('.',','),color=INK,va='center',fontsize=9)
axr=ax2.secondary_yaxis('right',functions=(lambda v:v/np.pi,lambda r:r*np.pi))
axr.set_ylabel('Radumdrehungen',color=SEC); axr.tick_params(colors=SEC)
ax2.set_xlim(0,15); ax2.set_ylim(0,30)
ax2.set_xlabel('Zeit  [s]'); ax2.set_ylabel('Strecke  [Raddurchmesser]')
ax2.set_title('Strecke über die Zeit',loc='left',fontsize=12,color=INK,fontweight='bold')
ax2.grid(color=GRID,lw=0.8); ax2.legend(loc='upper left',frameon=False,fontsize=9)
for s in ['top']: ax2.spines[s].set_visible(False)
fig.text(0.06,0.015,f'Linkes = rechtes Rad → Odometrie fährt geradeaus. Gemessen: {str(round(float(rev[-1]),1)).replace('.',',')} Radumdrehungen (Speichenfrequenz ≈ {str(round(float(d['ref']),1)).replace('.',',')} Hz bei 11 Speichen), '
         'Ist-Position über Boden-Tracking (Homographie) aus dem Video. Einheit: 1 = Raddurchmesser, Umfang = π. Genauigkeit ca. ±15 %.\nFrame 0–40 auf Startpose gesetzt (Kameraeinstellung im ersten Frame abweichend).',fontsize=8,color=SEC)
fig.savefig(W+'Soll_Ist_Odometrie.png',bbox_inches='tight',facecolor='white')
