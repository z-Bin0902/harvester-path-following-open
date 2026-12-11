"""Render matched per-pose measurements and scene-equal stage means as print-ready plots."""
import csv
from pathlib import Path

import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np

from benchmark import OUT

font='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
font_manager.fontManager.addfont(font)
mpl.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),'font.size':9,
    'pdf.fonttype':42,'ps.fonttype':42,'axes.spines.top':False,'axes.spines.right':False,
    'axes.linewidth':.7,'axes.edgecolor':'#647179','axes.labelcolor':'#252D31','text.color':'#252D31',
    'xtick.color':'#36454C','ytick.color':'#36454C','xtick.major.width':.7,'ytick.major.width':.7,
    'axes.unicode_minus':False,'figure.facecolor':'white'})
STYLE={'RL':('原 M-s04','#5D6C7A','o'),'FG':('Fixed-MPC','#126090','s'),
       'MHE':('MHE-MPC','#8D6FA5','D'),'NEW':('同预算 3 点 RL','#008B72','^'),
       'DENSE':('13 点 RL','#BC4C18','*')}
LEVELS=['small','toward','away','opposite_small','opposite_large']
PHASES={'initial':'上线阶段','straight':'稳定直线阶段','bend':'转弯阶段'}
DIRECTIONS={'L':'左弯','R':'右弯'}
TRACKS={'primary':'主工况','holdout':'既有留出工况'}
def read(path):
    with path.open() as f:return list(csv.DictReader(f))
def legend():
    return [Line2D([],[],ls='none',marker=m,ms=9 if a=='DENSE' else 6,markeredgewidth=1.05,
               color=c,mfc=c if a=='DENSE' else 'white',label=label) for a,(label,c,m) in STYLE.items()]
def save(fig,dest,name):
    fig.savefig(dest/(name+'.pdf'),bbox_inches='tight',pad_inches=.055)
    fig.savefig(dest/(name+'.png'),dpi=330,bbox_inches='tight',pad_inches=.055)
    plt.close(fig)
def number(x):
    x=int(x)
    return f'{x:+d}'
def main():
    runs=read(OUT/'phase_scores.csv')
    means=read(OUT/'by_side.csv')
    folder=OUT/'figures';folder.mkdir(exist_ok=True)
    for idx,(phase,title) in enumerate(PHASES.items(),1):
        col=phase+'_rms_cm'
        lim=max(float(r[col]) for r in runs)*1.08
        fig,axes=plt.subplots(2,2,figsize=(7.35,5.9),sharex=True,gridspec_kw={'height_ratios':[5.2,2.4]})
        fig.subplots_adjust(top=.88,bottom=.15,left=.135,right=.975,wspace=.43,hspace=.34)
        for row,track in enumerate(TRACKS):
            levels=LEVELS if row==0 else ['toward','away']
            for j,side in enumerate(DIRECTIONS):
                ax=axes[row,j];group=[r for r in runs if r['track']==track and r['side']==side]
                vals={(r['level'],r['arm']):r for r in group}
                ys=np.arange(len(levels))[::-1]
                for b,(arm,(label,color,marker)) in enumerate(STYLE.items()):
                    points=[float(vals[(lev,arm)][col]) for lev in levels]
                    ax.scatter(points,ys+(.25-.125*b),marker=marker,s=69 if arm=='DENSE' else 24,
                        facecolors=color if arm=='DENSE' else 'white',edgecolors=color,linewidths=1.,
                        zorder=5 if arm=='DENSE' else 3,clip_on=False)
                for y in ys[:-1]:ax.axhline(y-.5,color='#e8ecee',lw=.5,zorder=0)
                t=[number(round(float(vals[(lev,'DENSE')]['initial_ey_m'])*100))+',  '+number(float(vals[(lev,'DENSE')]['heading_deg'])) for lev in levels]
                ax.set_yticks(ys,t,fontsize=8.7);ax.tick_params(axis='y',length=0,pad=5)
                ax.set_ylim(-.53,len(ys)-.47);ax.set_xlim(0,lim)
                ax.xaxis.set_major_locator(MaxNLocator(nbins=5,min_n_ticks=3));ax.tick_params(axis='x',length=3,pad=2)
                ax.grid(axis='x',color='#E1E7E9',lw=.6,zorder=0)
                ax.set_title(f"({'abcd'[2*row+j]})  {TRACKS[track]} · {DIRECTIONS[side]}",loc='left',fontsize=10.5,pad=6)
                if j==0:ax.set_ylabel('初始横偏 (cm), 航向偏差 (°)',fontsize=9,labelpad=2)
                if row:ax.set_xlabel(title+'横向误差 RMS (cm)',labelpad=5)
        fig.legend(handles=legend(),loc='upper center',bbox_to_anchor=(.53,.986),
                   frameon=False,ncol=5,handletextpad=.4,columnspacing=1.15,fontsize=8.8)
        save(fig,folder,f'{idx:02d}_{phase}')
    fig,axes=plt.subplots(1,3,figsize=(8.2,3.55))
    fig.subplots_adjust(left=.13,bottom=.15,right=.977,top=.80,wspace=.23)
    slots=[('primary','L'),('primary','R'),('holdout','L'),('holdout','R')]
    for i,(ax,(phase,title)) in enumerate(zip(axes,PHASES.items())):
        ys=[3.3,2.3,1.,0.]
        for j,(arm,(label,color,marker)) in enumerate(STYLE.items()):
            points=[float(next(r for r in means if (r['track'],r['side'],r['arm'])==(track,side,arm))[phase+'_mean_cm']) for track,side in slots]
            ax.scatter(points,np.array(ys)+(.26-.13*j),marker=marker,s=72 if arm=='DENSE' else 26,
                       facecolors=color if arm=='DENSE' else 'white',edgecolors=color,linewidths=1.,zorder=5)
        ax.set_title(f"({'abc'[i]})  {title}",loc='left',fontsize=10.5,pad=8)
        ax.set_xlabel('横向误差 RMS (cm)',labelpad=5)
        ax.set_ylim(-.48,3.8);ax.set_yticks(ys, ['主工况 · 左弯','主工况 · 右弯','既有留出 · 左弯','既有留出 · 右弯'] if i==0 else [])
        ax.tick_params(axis='y',length=0);ax.xaxis.set_major_locator(MaxNLocator(nbins=4,min_n_ticks=3))
        ax.axhline(1.65,lw=.7,color='#a2b1b8',ls='--');ax.grid(axis='x',color='#E1E7E9',lw=.6,zorder=0)
    fig.legend(handles=legend(),loc='upper center',bbox_to_anchor=(.53,.99),frameon=False,ncol=5,handletextpad=.4,columnspacing=1.1)
    save(fig,folder,'04_phase_means')
if __name__=='__main__':main()
