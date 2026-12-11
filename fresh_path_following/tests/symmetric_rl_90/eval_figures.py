"""Paper figures from the independent scored quarter turns."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

OUT=Path(__file__).resolve().parents[2]/'results/symmetric_rl_90/evaluation'
ARMS={'NEW':('Symmetric RL','#00665f','o'),'RL':('M-s04','#2866a0','D'),
      'FG':('Fixed-MPC','#a24927','s'),'MHE':('MHE-MPC','#70458b','^')}
ORDER=[('primary',name) for name in ('opposite_small','opposite_large','small','toward','away')]+[('holdout','toward'),('holdout','away')]

def rows(name):
    with (OUT/name).open() as f:return list(csv.DictReader(f))

def save(fig,stem):
    for ext in ('pdf','png'):
        fig.savefig(OUT/f'{stem}.{ext}',dpi=330,bbox_inches='tight',pad_inches=.06)
    plt.close(fig)

def label(row):
    return f"{100*float(row['initial_ey_m']):+.0f} cm, {float(row['heading_deg']):+.0f}°"

def main():
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,'axes.spines.top':False,'axes.spines.right':False})
    index={(r['track'],r['level'],r['side'],r['arm']):r for r in rows('phase_scores.csv')}
    for phase,title,desc in [('initial','Initial path acquisition','First 6 seconds on the entrance straight.'),
                             ('straight','Stable straight-line tracking','Straight sections outside acquisition and corner recovery.'),
                             ('bend','Turning and exit recovery','Quarter-circle arc and the first 6 seconds after exit.')]:
        fig,axes=plt.subplots(1,2,figsize=(9.5,4.7),sharex=True)
        maxv=max(float(r[f'{phase}_rms_cm']) for r in index.values())
        offsets=(-.21,-.07,.07,.21)
        for side,ax in zip(('L','R'),axes):
            for off,(arm,(name,color,marker)) in zip(offsets,ARMS.items()):
                x=[float(index[track,level,side,arm][f'{phase}_rms_cm']) for track,level in ORDER]
                ax.scatter(x,np.arange(len(x))+off,s=30,facecolors=color if arm=='NEW' else 'white',edgecolors=color,marker=marker,lw=1.25, label=name,zorder=4)
            ax.set_yticks(range(7),[label(index[track,level,side,'NEW']) for track,level in ORDER]);ax.set_ylim(6.6,-.6)
            ax.set_xlim(0,maxv*1.10);ax.set_xlabel('Lateral RMS (cm)');ax.grid(axis='x',color='#dadfdc',lw=.7)
            ax.axhline(4.5,color='#858b89',lw=.7,ls='--');ax.set_title('Left turns' if side=='L' else 'Right turns',loc='left',fontweight='bold')
        fig.subplots_adjust(left=.13,right=.98,bottom=.14,top=.75,wspace=.43)
        fig.text(.02,.96,title+' at 90° headlands',fontsize=15,fontweight='bold');fig.text(.02,.90,desc+' Upper five: primary. Lower two: held-out geometry.',size=9)
        h,l=axes[0].get_legend_handles_labels();fig.legend(h,l,loc='upper center',bbox_to_anchor=(.52,.88),ncol=4,frameon=False)
        save(fig,'phase_'+phase)
    pairs={(r['track'],r['level'],r['side']):r for r in rows('paired_goals.csv')}
    fig,axes=plt.subplots(1,2,figsize=(10.2,4.7),sharex=True)
    for side,ax in zip(('L','R'),axes):
        vals=np.array([float(pairs[track,level,side]['delta_cm']) for track,level in ORDER])
        labels=[label(index[track,level,side,'NEW']) for track,level in ORDER]
        ax.barh(range(7),vals,color=['#1d766c' if v<0 else '#b95134' for v in vals],height=.6)
        ax.set_yticks(range(7),labels);ax.invert_yaxis();ax.axvline(0,color='#1f2930',lw=.9)
        ax.axhline(4.5,color='#858b89',ls='--',lw=.7);ax.grid(axis='x',color='#d7deda',lw=.6);ax.set_axisbelow(True)
        ax.set_title('Left turns · versus M-s04' if side=='L' else 'Right turns · versus Fixed-MPC',loc='left',fontweight='bold')
        ax.set_xlabel('Candidate minus comparator RMS (cm)')
    fig.subplots_adjust(left=.13,right=.98,bottom=.14,top=.78,wspace=.4)
    fig.text(.02,.95,'Paired turning-phase accuracy',fontsize=15,fontweight='bold')
    fig.text(.02,.89,'Negative values favor the trained policy. Upper five: primary. Lower two: held-out geometry.',size=9)
    save(fig,'turn_goals')
    # Preselected severe starting pose. Keep the actual signed response in cm.
    fig,axes=plt.subplots(2,3,figsize=(10.7,5.6),sharex='col')
    for i,side in enumerate(('L','R')):
        for arm,(name,color,_) in ARMS.items():
            row=index['primary','away',side,arm]
            path=Path(__file__).resolve().parents[2]/row['source']/'series.csv'
            with path.open() as stream:series=list(csv.DictReader(stream))
            t=np.array([float(v['t_s']) for v in series])
            y=np.array([100*float(v['ey_truth_m']) for v in series])
            arc=np.array([abs(float(v['kappa_per_m']))>1e-9 for v in series])
            entry=t[arc][0];exit_t=t[arc][-1]
            masks=(t<6, (t>=6)&(t<entry), (t>=entry)&(t<=exit_t+6+1e-8))
            for j,mask in enumerate(masks):
                x=t[mask] if j!=2 else t[mask]-entry
                axes[i,j].plot(x,y[mask],color=color,lw=1.85 if arm=='NEW' else 1.1,ls={'NEW':'-','RL':'--','FG':'-.','MHE':':'}[arm],label=name)
        for j,ax in enumerate(axes[i]):
            ax.grid(axis='both',lw=.52,color='#dedfdf');ax.axhline(0,color='#899490',lw=.65,zorder=0)
            if i==0:ax.set_title(['Acquisition','Entrance straight after 6 s','Turn and exit recovery'][j],loc='left',fontweight='bold',fontsize=10)
            if j==0:ax.set_ylabel(('Left' if i==0 else 'Right')+' turn · error (cm)')
            if i==1:ax.set_xlabel('Time from arc entry (s)' if j==2 else 'Time from start (s)')
    fig.subplots_adjust(left=.085,right=.985,top=.76,bottom=.12,wspace=.32,hspace=.27)
    fig.text(.035,.955,'Signed lateral error after an outward-facing start',fontsize=15,fontweight='bold')
    fig.text(.035,.90,'Primary quarter turns, 1.0 m/s. Mirrored initial position offsets of 60 cm and heading errors of 10°.',fontsize=9)
    handles,labels=axes[0,0].get_legend_handles_labels()
    fig.legend(handles,labels,loc='upper center',bbox_to_anchor=(.54,.88),ncol=4,frameon=False)
    save(fig,'primary_away_time_series')

if __name__=='__main__':main()
