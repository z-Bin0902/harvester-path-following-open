"""Render the audited large-initial-error mirror experiments with equal panel scales."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/large_initial_mirror_20261127'
LEVELS = ('toward', 'away')
ARMS = ('RL', 'FG', 'MHE')
LABEL = {'RL': 'M-s04', 'FG': 'Fixed-MPC', 'MHE': 'MHE-MPC'}
COLOR = {'RL': '#22678d', 'FG': '#c36827', 'MHE': '#34725a'}
LINE = {'RL': '-', 'FG': '--', 'MHE': '-.'}
BAND = '#e9e9f0'


def read_csv(path):
    with path.open(newline='') as file:
        return list(csv.DictReader(file))


def trajectory(level, side, arm):
    rows = read_csv(OUT / 'runs' / f'{level}_{side}_{arm}' / 'series.csv')
    ticks = np.array([float(row['time_from_score_start_s']) for row in rows]) / .2
    assert np.max(np.abs(ticks - np.round(ticks))) < 1e-6
    tick = np.round(ticks).astype(int)
    assert np.all(np.diff(tick) == 1) and tick[0] == 0
    ey = np.array([100 * float(row['ey_truth_m']) for row in rows])
    kappa = np.array([float(row['kappa_per_m']) for row in rows])
    turn = np.flatnonzero(np.abs(kappa) > 1e-9)
    assert np.all(np.diff(turn) == 1) and turn.size
    mask = (tick >= tick[turn[0]]) & (tick <= tick[turn[-1]] + 30)
    return tick, ey, tick[turn[0]]*.2, tick[turn[-1]]*.2, float(np.sqrt(np.mean(ey[mask]**2)))


def render():
    phases = {(r['level'], r['direction'], r['arm']):r for r in read_csv(OUT/'phase_scores.csv')}
    pairs = {(r['level'], r['arm']):r for r in read_csv(OUT/'mirror_pairs.csv')}
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,
                         'axes.spines.top':False,'axes.spines.right':False})
    fig, axes = plt.subplots(2, 2, figsize=(8.45, 5.05),
                             gridspec_kw={'width_ratios':[2.45, 1.25]},
                             sharex='col', sharey='col')
    fig.subplots_adjust(left=.093, right=.825, top=.77, bottom=.18, hspace=.54, wspace=.38)
    fig.text(.093,.954,'Left–right symmetry with a 60 cm initial lateral offset',
             size=13, weight='bold')
    fig.text(.093,.906,'Mirrored 60° turns   ·   1.0 m/s   ·   5.8 m radius   ·   Zero lateral force',size=9)
    handles=[Line2D([],[],color=COLOR[a],ls=LINE[a],lw=1.65,label=LABEL[a]) for a in ARMS]
    handles.append(Patch(facecolor=BAND,label='Circular arc'))
    handles.extend([
        Line2D([], [], ls='none', marker='o', ms=4.5, mfc='white', mec='#37434a', label='Left turn'),
        Line2D([], [], ls='none', marker='D', ms=4.5, mfc='#37434a', mec='#37434a', label='Right turn'),
    ])
    fig.legend(handles=handles,loc='upper left',bbox_to_anchor=(.085,.877),frameon=False,
               borderpad=0,handlelength=1.9,columnspacing=1.4,ncol=len(handles),fontsize=8)
    ymax=xmax=trmax=0.
    for row, level in enumerate(LEVELS):
        trace_ax, rms_ax = axes[row]
        spans=[]
        for arm_index, arm in enumerate(ARMS):
            left = trajectory(level,'L',arm)
            right = trajectory(level,'R',arm)
            n = min(len(left[0]),len(right[0]))
            assert np.array_equal(left[0][:n],right[0][:n])
            t = left[0][:n]*.2
            residual = np.abs(left[1][:n] + right[1][:n])
            np.testing.assert_allclose(max(residual),float(pairs[level,arm]['max_mirror_residual_cm']),atol=1e-6)
            ymax=max(ymax,max(residual));trmax=max(trmax,t[-1])
            trace_ax.plot(t,residual,color=COLOR[arm],ls=LINE[arm],lw=1.6,alpha=1, zorder=4-arm_index)
            spans += [left[2:4], right[2:4]]
            vals = [left[-1],right[-1]]
            for i,side in enumerate(('L','R')):
                np.testing.assert_allclose(vals[i],float(phases[level,side,arm]['bend_rms_cm']),atol=1e-7)
            xmax = max(xmax,*vals)
            # Shape and position distinguish the two sides even when their values coincide.
            offsets = [-.095,.095]
            rms_ax.plot(vals,[arm_index+z for z in offsets],lw=1,color=COLOR[arm])
            for i,v in enumerate(vals):
                rms_ax.plot(v,arm_index+offsets[i],marker=['o','D'][i],ms=4.5,
                            mfc=('white' if i==0 else COLOR[arm]),mec=COLOR[arm],mew=1)
            rms_ax.text(1.03,arm_index,f'{vals[0]:.2f} / {vals[1]:.2f}',
                        transform=rms_ax.get_yaxis_transform(),va='center',ha='left',fontsize=8.2)
        trace_ax.axvspan(min(o for o,_ in spans),max(f for _,f in spans),color=BAND,ec='none',zorder=-4)
        path_title={'toward':'Toward the path','away':'Away from the path'}[level]
        trace_ax.set_title(f"({'ac'[row]})  {path_title}",loc='left',fontsize=10.5,weight='semibold',pad=5)
        trace_ax.set_ylabel('Mirror residual (cm)')
        rms_ax.set_title(f"({'bd'[row]})  Turn RMS",loc='left',fontsize=10.5,weight='semibold',pad=5)
        rms_ax.text(1.03,1.01,'L / R (cm)',ha='left',va='bottom',transform=rms_ax.transAxes,
                    weight='semibold',fontsize=8)
        rms_ax.set_yticks(range(len(ARMS)),[LABEL[a] for a in ARMS])
        rms_ax.tick_params(axis='y',length=0,pad=4);rms_ax.set_ylim(2.56,-.56)
        for ax, axis in [(trace_ax,'y'),(rms_ax,'x')]:
            ax.grid(axis=axis,lw=.55,color='#d7dce1',zorder=-5)
            ax.spines['left'].set_color('#79848c');ax.spines['bottom'].set_color('#79848c')
            ax.tick_params(axis='x',labelsize=8,pad=2)
    axes[1,0].set_xlim(0,trmax)
    axes[1,0].set_ylim(-ymax*.03,ymax*1.1);axes[1,0].yaxis.set_major_locator(MaxNLocator(4))
    axes[1,1].set_xlim(0,xmax*1.1);axes[1,1].xaxis.set_major_locator(MaxNLocator(4))
    axes[1,0].set_xlabel('Time from run start (s)');axes[1,1].set_xlabel('Lateral RMS (cm)')
    fig.text(.093,.060,'Mirror residual = |$e_{y,L} + e_{y,R}$| at the same time. Turning RMS includes 6 s after arc exit.',
             size=8,color='#42505a')
    fig.text(.093,.022,'The right turn starts at −0.60 m with +10° (toward) or −10° (away). The left turn uses opposite signs.',
             size=8,color='#42505a')
    for ext in ('pdf','png'):
        fig.savefig(OUT/f'mirror_large_initial.{ext}',dpi=360)
    plt.close(fig)


if __name__ == '__main__':
    render()
