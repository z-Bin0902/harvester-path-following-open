"""Plot paired phase accuracy and signed error histories for every independent confirmation case."""
import csv

import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np

from confirm_launch import OUT

font='/System/Library/Fonts/Hiragino Sans GB.ttc'
font_manager.fontManager.addfont(font)
mpl.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),'font.size':8.5,
    'axes.spines.right':False,'axes.spines.top':False,'axes.unicode_minus':False,'axes.linewidth':.65,
    'axes.edgecolor':'#57676E','xtick.color':'#34434A','ytick.color':'#34434A','pdf.fonttype':42,'ps.fonttype':42})
STYLE={'raw3':('原 M-s04','#5D6C7A','o','--'),'fixed':('Fixed-MPC','#126090','s','-.'),
       'matched3':('同预算 3 点 RL','#008B72','^',':'),'dense13':('13 点 RL','#BC4C18','*','-')}
CASES=[('tight','toward'),('tight','away'),('wide','toward'),('wide','away')]
ATTITUDE={'toward':'朝向路径','away':'背离路径'}
SIDES={'L':'左弯','R':'右弯'}
PHASES={'initial':'上线','straight':'稳定直线','bend':'转弯'}
DEST=OUT/'figures'

def read(file):
    with file.open() as f:return list(csv.DictReader(f))

def save(fig,name):
    for ext in ['pdf','png']:
        fig.savefig(DEST/(name+'.'+ext),dpi=320,bbox_inches='tight',pad_inches=.07)
    plt.close(fig)

def legend(fig,positions,lines=False):
    items=[Line2D([],[],label=label,color=color,linestyle=style if lines else 'none',
           marker=None if lines else marker,markerfacecolor=color if arm=='dense13' else 'white',
           markersize=9 if arm=='dense13' else 6,linewidth=1.65 if arm=='dense13' else 1.25)
           for arm,(label,color,marker,style) in STYLE.items()]
    fig.legend(handles=items,loc='upper center',bbox_to_anchor=positions,ncol=4,frameon=False,
               columnspacing=1.55,handletextpad=.45,fontsize=9,handlelength=1.9 if lines else 1.2)

def phase_figure(index):
    fig,axarr=plt.subplots(3,2,figsize=(7.65,7.4))
    fig.subplots_adjust(left=.19,right=.98,top=.93,bottom=.094,hspace=.62,wspace=.19)
    legend(fig,(.55,.995))
    for row,(phase,zh) in enumerate(PHASES.items()):
        key=phase+'_rms_cm';lim=max(float(r[key]) for r in index.values())*1.07
        for col,(side,side_zh) in enumerate(SIDES.items()):
            ax=axarr[row,col]; ys=np.arange(len(CASES))[::-1]
            for pos,(arm,(_,color,marker,_)) in enumerate(STYLE.items()):
                dat=[float(index[geom,att,side,arm][key]) for geom,att in CASES]
                ax.scatter(dat,ys+(.24-.16*pos),s=65 if arm=='dense13' else 21,marker=marker,
                           c=color if arm=='dense13' else 'white',edgecolors=color,linewidths=.95,zorder=4,clip_on=False)
            ax.set_xlim(0,lim);ax.set_ylim(-.56,3.55);ax.grid(axis='x',color='#DDE2E4',lw=.55)
            ax.set_yticks(ys,[f"{('紧弯' if g=='tight' else '缓弯')} · {ATTITUDE[a]}" for g,a in CASES] if col==0 else ['']*4)
            ax.tick_params(axis='y',length=0,pad=5);ax.xaxis.set_major_locator(MaxNLocator(5))
            ax.axhline(1.5,color='#ADB9BD',lw=.7,ls=':')
            ax.set_title(f"({'abcdef'[2*row+col]})  {zh} · {side_zh}",loc='left',fontsize=10)
            ax.set_xlabel('横向误差 RMS (cm)')
    fig.text(.19,.014,'紧弯 R = 5.30 m，车速 1.25 m/s；缓弯 R = 5.70 m，车速 0.85 m/s。',fontsize=8.2)
    save(fig,'phase_comparison')

def signed_figure(index):
    fig,axes=plt.subplots(4,2,figsize=(7.65,8.15))
    fig.subplots_adjust(left=.10,right=.98,top=.93,bottom=.10,hspace=.63,wspace=.28)
    legend(fig,(.54,.995),True)
    for i,(geom,att) in enumerate(CASES):
        ylims=[]
        for j,(side,side_zh) in enumerate(SIDES.items()):
            ax=axes[i,j]
            r=index[geom,att,side,'dense13']; radius=float(r['R_m']);speed=float(r['speed_mps']);end=np.pi*radius/2
            for arm,(_,color,_,style) in STYLE.items():
                r=index[geom,att,side,arm];dat=read(OUT/'runs'/r['id']/'series.csv')
                lead=float(r['lead_in_m'])
                st=np.array([float(v['s_truth_m'])-lead for v in dat]);ey=np.array([100*float(v['ey_truth_m']) for v in dat])
                select=(st>=-3.05)&(st<=end+speed*6+.2)
                ax.plot(st[select],ey[select],color=color,ls=style,lw=1.6 if arm=='dense13' else 1.2,zorder=4 if arm=='dense13' else 3)
                ylims.extend(ey[select])
            ax.set_xlim(-3,end+speed*6);ax.axvspan(0,end,color='#EAF1F3',zorder=0)
            ax.axhline(0,color='#89999E',lw=.65,zorder=1)
            ax.set_title(f"({'abcdefgh'[2*i+j]})  {side_zh} · {('紧弯' if geom=='tight' else '缓弯')} · {ATTITUDE[att]}",loc='left',fontsize=9.25)
            if not j:ax.set_ylabel('横向误差 (cm)')
            ax.xaxis.set_major_locator(MaxNLocator(6));ax.yaxis.set_major_locator(MaxNLocator(4))
            if i==3:ax.set_xlabel('相对入弯点的路径弧长 (m)')
        lim=max(abs(np.asarray(ylims)))*1.09
        for ax in axes[i]:ax.set_ylim(-lim,lim)
    fig.text(.10,.014,'阴影为 90° 圆弧。正负号沿参考路径局部法向定义，入弯前与出弯后为直线。',fontsize=8.2)
    save(fig,'turn_response')

if __name__=='__main__':
    DEST.mkdir(exist_ok=True)
    bykey={(r['geometry'],r['attitude'],r['side'],r['arm']):r for r in read(OUT/'phase_scores.csv')}
    assert len(bykey)==32
    phase_figure(bykey);signed_figure(bykey)
