"""Plot teacher loss and like-for-like closed-loop development scores."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

STUDY=Path(__file__).resolve().parents[2]/'results/symmetric_rl_90'
TRAIN=STUDY/'training'


def main():
    records=json.loads((TRAIN/'imitation.json').read_bytes())['checkpoints']
    audit=json.loads((TRAIN/'learning_audit.json').read_bytes())
    dev=audit['development']
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,
                        'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(1,2,figsize=(8.65,3.55))
    fig.subplots_adjust(left=.082,bottom=.19,right=.985,top=.84,wspace=.34)
    a,b=axes
    for field,label,color,style in [('new_teacher_train','New teacher states','#176884','-'),
                           ('corrective_train','Student-visited states','#ac4b20','-'),
                           ('historical_holdout','Historical action holdout','#727b7f','--')]:
        a.plot([r['step'] for r in records],[3.2*r[field] for r in records],color=color,ls=style,
               marker='o',markersize=3.1,linewidth=1.5,label=label)
    a.set(title='(a) Imitation pretraining',xlabel='Adam update',ylabel='Steering-increment RMSE (° per tick)')
    a.legend(frameon=False,fontsize=8)
    xx=np.arange(len(dev))
    for field,label,color,marker in [('mean_bend_cm','Six-scene mean','#176884','o'),
                                    ('worst_bend_cm','Worst scene','#ac4b20','D')]:
        b.plot(xx,[r[field] for r in dev],color=color,marker=marker,ls='-',ms=4,label=label)
    labels=['BC' if r['checkpoint']=='bc' else r['checkpoint'].upper() for r in dev]
    chosen=[r['checkpoint'] for r in dev].index(audit['selected'])
    b.axvline(chosen,linewidth=1,ls=':',color='#65777b',label='Selected checkpoint')
    b.set_xticks(xx,labels)
    b.set(title='(b) Closed-loop development',xlabel='Policy checkpoint',ylabel='Turning lateral RMS (cm)')
    b.legend(frameon=False,fontsize=8)
    for ax in axes:
        ax.set_ylim(bottom=0)
        ax.grid(axis='y',color='#dce1e2',lw=.6)
        ax.set_axisbelow(True)
    for ext in ('pdf','png'):
        fig.savefig(TRAIN/f'learning_history.{ext}',dpi=330,bbox_inches='tight',facecolor='white')
    plt.close(fig)


if __name__=='__main__':
    main()
