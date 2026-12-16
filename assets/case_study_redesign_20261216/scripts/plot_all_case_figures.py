"""Rebuild all book figures from the packaged observations. Never trim the canvas."""
from pathlib import Path
import argparse
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator

ROOT=Path(__file__).resolve().parents[1]
for font in Path('/usr/share/fonts/truetype/msttcorefonts').glob('Times_New_Roman*.ttf'):
    fm.fontManager.addfont(font)
fm.findfont('Times New Roman',fallback_to_default=False)
plt.rcParams.update({'font.family':'Times New Roman','mathtext.fontset':'stix','font.size':7.5,
 'axes.labelsize':7.5,'axes.titlesize':7.5,'xtick.labelsize':6.8,'ytick.labelsize':6.8,
 'legend.fontsize':6.8,'legend.frameon':False,'axes.spines.top':False,'axes.spines.right':False,
 'axes.linewidth':.7,'lines.linewidth':1.02,'xtick.major.width':.7,'ytick.major.width':.7,
 'xtick.major.size':2.3,'ytick.major.size':2.3,'xtick.major.pad':2,'ytick.major.pad':2,
 'axes.labelpad':2,'path.simplify':False,'pdf.fonttype':42,'savefig.dpi':600})
N,B,G,R,F,S='#1B2A41','#2B5B84','#3B7D23','#A63A3A','#4A5568','#E2E8F0'
def data(k):
    with np.load(ROOT/'raw_data'/(k+'.npz')) as a:return dict(a)
def style(c):
    return dict(color=c,ls={B:(0,(5,2)),R:(0,(2,1.4)),F:'--'}.get(c,'-'),lw=.75 if c==F else 1.02)
def draw(ax,z,y,c):
    ax.plot(z['t'],y,**style(c))
def grid(names,legend=(),height=3.42):
    rows=len(names)//2
    fig,axes=plt.subplots(rows,2,figsize=(4.657,height),squeeze=False)
    fig.subplots_adjust(left=.105,right=.978,bottom=.112,top=.86 if legend else .924,
                        hspace=.72 if rows==3 else .55,wspace=.38)
    axes=axes.ravel()
    for i,(a,name) in enumerate(zip(axes,names)):
        a.set_title('('+chr(97+i)+')  '+name,loc='left',pad=3)
        a.grid(axis='y',color='#BECAD4',alpha=.35,lw=.55)
        a.set_axisbelow(True)
        a.margins(x=.012,y=.11)
        a.yaxis.set_major_locator(MaxNLocator(3,min_n_ticks=2))
        a.xaxis.set_major_locator(MaxNLocator(5,steps=[1,2,2.5,5,10]))
        if i>=len(axes)-2:a.set_xlabel('Time (s)')
    if legend:
        fig.legend([Line2D([],[],**style(c)) for _,c in legend],[s for s,_ in legend],
                   loc='upper center',ncol=len(legend),borderaxespad=.15,columnspacing=1.35,handlelength=2.4)
    return fig,axes
def save(fig,n):
    out=ROOT/'figures'
    out.mkdir(exist_ok=True)
    fig.canvas.draw()
    for ax in fig.axes:
        b=ax.get_tightbbox(fig.canvas.get_renderer())
        if b.xmin<0 or b.ymin<0 or b.xmax>fig.bbox.width or b.ymax>fig.bbox.height:print('check bounds',n,b)
    for ext in ('png','pdf'):
        fig.savefig(out/f'Figure_5_{n}.{ext}',dpi=600,metadata={'CreationDate':None} if ext=='pdf' else None)
    plt.close(fig)
def note(a,s,loc=(.97,.92),c=F):
    a.text(*loc,s,transform=a.transAxes,fontsize=6.7,ha='right',va='top',color=c)
def legend(a,*names):
    a.legend(names,loc='best',handlelength=1.6,borderaxespad=.05,labelspacing=.12,handletextpad=.4)
def rms(x):return np.sqrt(np.mean(np.sum(x[:,:,:3]**2,2),axis=0))

def learning():
    f,a=grid(['Wind, force label and estimate (N)','Wind, rollout RMS (cm)','Wind, position error (cm)','Calm, full-model RMS (cm)'],
        [('Rigid',R),('Drag',B),('GP',N),('Force label',F)])
    v=data('ii1_validation')
    a[0].plot(v['label_t'],v['lab_B'][:,0],**style(F))
    for k,c in [('nominal',R),('drag',B),('gp',N)]:
        a[0].plot(v['label_t'],v[k+'_B'][:,0],**style(c))
        a[1].plot(v['horizon_t'],100*rms(v[k]),**style(c))
        z=data('ii1_'+k+'_0')
        draw(a[2],z,z['error']*100,c)
    note(a[0],'Body x')
    a[0].set_xlabel('Flight time (s)')
    a[1].set_xlabel('Prediction time (s)')
    a[3].set_xlabel('Prediction time (s)')
    v=data('ii1_full_validation')
    for k,c in [('old',R),('wide',B),('nonlinear',G)]:
        a[3].plot(v['horizon_t'],100*rms(v[k]),**style(c))
    legend(a[3],'Narrow, linear','Wide, linear','Wide, structured')
    save(f,24)
    f,a=grid(['Mean episode return','Training RMS (cm)','Calm, position error (cm)','Crosswind, position error (cm)',
              'Traversal RMS by seed (cm)','Compute time (ms, log scale)'],[('PPO',B),('PPO + DR',G)],3.6)
    pooled=[]
    for dr,c in enumerate((B,G)):
        for seed in (731,732,733):
            h=np.load(ROOT/'models'/f'actor_{dr}_{seed}.npz')['history']
            for i in range(2):
                a[i].plot(h[:,0]/1e6,h[:,i+1]*(100 if i else 1),alpha=.72,**style(c))
                a[i].set_xlabel('')
            y=[]
            for j,mode in enumerate(('calm','crosswind')):
                z=data(f'ii2_{mode}_{dr}_{seed}')
                a[2+j].plot(z['t'],100*z['error'],alpha=.83,**style(c))
                y.append(np.sqrt(np.mean(z['error'][(z['t']>=1)&(z['t']<13)]**2))*100)
                pooled.extend(z['actor_ms'])
            a[4].scatter(np.arange(2)+(dr-.5)*.22,y,s=10,marker='o' if not dr else '^',color=c)
    a[0].set_title('(a)  Return vs steps (million)',loc='left')
    a[1].set_title('(b)  RMS (cm) vs steps (million)',loc='left')
    a[2].set_title('(c)  Calm, error (cm) vs time (s)',loc='left')
    a[3].set_title('(d)  Wind, error (cm) vs time (s)',loc='left')
    a[3].axvspan(2,11,facecolor=S,zorder=-1)
    a[4].set_xticks([0,1],['Calm','Wind'])
    a[4].set_xlim(-.45,1.45)
    a[4].axhline(10,**style(F))
    a[4].set_xlabel('10 cm acceptance threshold')
    a[5].set_yscale('log')
    for i,s in enumerate([pooled]+[np.hstack([data(f'ii1_{k}_{r}')['solve_time_ms'] for r in (0,1)]) for k in ('nominal','gp')]):
        y=np.nanpercentile(s,[50,95,100])
        a[5].plot([i]*3,y,color=N)
        for v,marker in zip(y,'os^'):a[5].plot(i,v,marker=marker,ms=3,color=N)
    a[5].set_xticks([0,1,2],['Actor','Rigid','GP'])
    a[5].set_xlim(-.48,2.48)
    a[5].set_yticks([.01,1,100],['0.01','1','100'])
    a[5].set_xlabel('Circle, square, triangle = P50, P95, max')
    save(f,25)
    f,a=grid(['Thrust-axis tilt (deg)','Pitch moment (N m)','Moment correction (N m)','Position error (m)'],
        [('Unfiltered',R),('Filtered',N),('Candidate',B),('30° limit',F)])
    for mode,c in [(0,R),(2,N)]:
        z=data(f'ii3_limit_{mode}_731')
        a[0].plot(z['physics_t'],np.degrees(np.arccos(np.clip(z['physics_R'][:,2,2],-1,1))),**style(c))
        draw(a[3],z,z['error'],c)
    a[0].axhline(30,**style(F))
    draw(a[1],z,z['tau_cand'][:,1],B)
    draw(a[1],z,z['tau_c'][:,1],N)
    draw(a[2],z,np.linalg.norm(z['tau_c']-z['tau_cand'],axis=1),N)
    for i,c in [(0,F),(1,B),(2,G)]:
        a[2].plot(z['t'],np.where(z['filter_mode']==i,-.026,np.nan),ls='',marker='|',ms=3,color=c)
    a[2].set_ylim(bottom=-.045)
    for x,color,l in [(.29,F,'Pass'),(.62,B,'Project'),(.98,G,'Backup')]:note(a[2],l,(x,.98),color)
    a[2].set_ylim(top=a[2].get_ylim()[1]*1.19)
    for ax in a[1:3]:ax.set_xlim(1.8,4.4)
    a[0].set_xlabel('Time (s)')
    a[1].set_xlabel('Time (s)')
    save(f,26)
