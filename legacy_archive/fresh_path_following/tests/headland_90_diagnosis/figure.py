"""Show the original signed trajectories and the one-change symmetry experiment."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2] / 'results'
BASE = ROOT / 'headland_90_20261127'
OUT = ROOT / 'headland_90_diagnosis_20261127'


def read(file):
    with file.open() as stream:
        return list(csv.DictReader(stream))


def lateral_trace(ax, group, panel_title):
    for side, label, color, style in [('L','Left turn','#176884','-'),('R','Right turn','#b94b22','--')]:
        rows = read(BASE/'runs'/f'{group}_{side}_RL'/'series.csv')
        t = np.array([float(r['t_s']) for r in rows])
        e = np.array([float(r['ey_truth_m'])*100 for r in rows])
        k = np.array([float(r['kappa_per_m']) for r in rows])
        if side=='L':
            ax.axvspan(t[k!=0].min(), t[k!=0].max(), color='#e8edf1', zorder=0)
        ax.plot(t,e,color=color,ls=style,lw=1.8,label=label)
        idx = np.argmin(abs(t-23.2))
        ax.plot(t[idx],e[idx],'o',ms=3.7,color=color)
    ax.axhline(0,color='#8999a0',lw=.65,zorder=0)
    ax.set(xlim=(16,33),ylim=(-17,8),ylabel='Signed lateral error (cm)')
    ax.set_xticks([16,20,24,28,32])
    ax.set_yticks([-15,-10,-5,0,5])
    ax.set_title(panel_title, loc='left', pad=5)


def main():
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,
                        'axes.spines.top':False,'axes.spines.right':False,'axes.axisbelow':True})
    fig = plt.figure(figsize=(10,5))
    grid = fig.add_gridspec(2,2,width_ratios=(1,1.25),left=.08,right=.98,top=.81,bottom=.14,wspace=.43,hspace=.49)
    top = fig.add_subplot(grid[0,0])
    bottom = fig.add_subplot(grid[1,0])
    lateral_trace(top,'away','(a) Original policy · left start +60 cm, +10°')
    lateral_trace(bottom,'opposite_large','(b) Original policy · left start −60 cm, +5°')
    bottom.set_xlabel('Time from start (s)')
    top.legend(loc='lower right',frameon=False,fontsize=8)
    ax=fig.add_subplot(grid[:,1])
    pairs={r['level']:r for r in read(OUT/'sym_pairs.csv')}
    labels, ticks = [], []
    for i, (level,label) in enumerate([('opposite_small','−30 / +5'),('opposite_large','−60 / +5'),
                     ('small','+30 / −5'),('toward','+60 / −10'),('away','+60 / +10')]):
        r=pairs[level]
        labels.append(label)
        ticks.append(i)
        for y,prefix,color,style,lab in [(i-.12,'base_','#354954','-','Original'),
                                        (i+.12,'','#007969',':','Symmetrized')]:
            values=[float(r[prefix+s+'_bend_rms_cm']) for s in ('left','right')]
            ax.plot(values,[y,y],style,color=color,lw=1.8,label=lab if i==0 else None)
            ax.scatter(values[0],y,s=45,facecolors='white',edgecolors=color,zorder=4)
            ax.scatter(values[1],y,s=15,c=color,marker='D',zorder=5)
    ax.set_yticks(ticks,labels)
    ax.set_ylim(4.6,-.6)
    ax.set_xlim(0,8.6)
    ax.set_xlabel('Turning-phase lateral RMS (cm)')
    ax.set_title('(c) Original and symmetrized steering',loc='left',pad=5)
    ax.set_ylabel('Left initial offset (cm) / heading (°)')
    ax.grid(axis='x',color='#dbe1e4',lw=.6)
    ax.legend(loc='upper left',bbox_to_anchor=(0,-.10),ncol=2,frameon=False,fontsize=8.5)
    fig.text(.08,.953,'Why mirrored 90° turns produce different tracking errors',fontsize=15,fontweight='bold')
    fig.text(.08,.896,'1.0 m/s, 5.8 m radius, zero side force. Shading marks the circular arc. Panel (c): open circle = left; diamond = right.',
             fontsize=9,color='#364851')
    for ext in ('png','pdf'):
        fig.savefig(OUT/f'direction_diagnosis.{ext}',dpi=330,facecolor='white')
    plt.close(fig)


if __name__=='__main__':
    main()
