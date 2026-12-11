"""Create publication figures for the closed-loop 90-degree headland study."""
import csv
import json
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/headland_90_20261127'
ARMS = ('RL', 'FG', 'MHE')
LEVELS = ('small', 'toward', 'away', 'opposite_small', 'opposite_large')
SIDES = ('L', 'R')
NAMES = ('M-s04', 'Fixed-MPC', 'MHE-MPC')
COLORS = ('#146389', '#ad5116', '#277451')
STYLES = ('-', '--', '-.')
MARKERS = ('o', 's', '^')
BAND = '#e6eaf0'
PHASES = ('initial', 'straight', 'bend')


def rows(path):
    with path.open(newline='') as file:
        return list(csv.DictReader(file))


def format_angle(value):
    return f'{value:+.0f}'.replace('-', '−')


def actor_legend(markers=False):
    return [
        Line2D([], [], color=COLORS[i], label=name, lw=1.7,
               ls='none' if markers else STYLES[i], marker=MARKERS[i] if markers else None,
               markersize=5.2, markerfacecolor='white', markeredgewidth=1.2)
        for i, name in enumerate(NAMES)
    ]


def save(fig, stem):
    for extension in ('pdf', 'png'):
        fig.savefig(OUT / f'{stem}.{extension}', dpi=360, facecolor='white')
    plt.close(fig)


def load_records():
    data = {}
    for row in rows(OUT / 'phase_scores.csv'):
        key = row['level'], row['direction'], row['arm']
        assert key not in data
        case_dir = ROOT / row['source']
        decl = json.loads((case_dir/'declaration.json').read_text())
        assert decl['arc_angle_deg'] == 90 and decl['speed_mps'] == 1 and decl['force_n'] == 0
        series = rows(case_dir/'series.csv')
        trace = {key:np.array([float(tick[key]) for tick in series]) for key in series[0]}
        t = trace['t_s']
        k = trace['kappa_per_m']
        arc = np.flatnonzero(np.abs(k) > 1e-9)
        assert len(arc) > 1 and np.all(np.diff(arc) == 1)
        assert np.allclose(np.abs(k[arc]), 1/decl['radius_m'])
        assert np.isclose(np.abs(trace['ref_psi_rad'][-1]), np.pi/2)
        assert np.isclose(trace['ey_truth_m'][0], float(row['initial_ey_m']))
        bend = (t >= t[arc[0]]) & (t <= t[arc[-1]] + 6)
        start = t < 6
        errors = 100.*trace['ey_truth_m']
        for phase, mask in zip(PHASES, (start, ~start & ~bend, bend)):
            value = np.sqrt(np.mean(errors[mask]**2))
            np.testing.assert_allclose(value,float(row[f'{phase}_rms_cm']),atol=1e-7)
        trace['e_cm'] = errors
        data[key] = row, trace, decl
    assert set(data) == {(level, side, arm) for level in LEVELS for side in SIDES for arm in ARMS}
    return data


def phase_figure(data):
    fig, axes = plt.subplots(1, 3, figsize=(8.55, 5.45), sharey=True)
    fig.subplots_adjust(left=.229, right=.971, top=.855, bottom=.167, wspace=.27)
    fig.legend(handles=actor_legend(markers=True), loc='upper left', bbox_to_anchor=(.225,.977),
               frameon=False, ncol=3, columnspacing=2.1, borderpad=0, handletextpad=.2)
    conditions = [(level, side) for side in SIDES for level in LEVELS]
    yy = np.array([i + (0.68 if i >= len(LEVELS) else 0) for i in range(len(conditions))])
    for ax, phase, heading, letter in zip(axes, PHASES, ('Acquisition','Steady straight','Turning'), 'abc'):
        ax.set_title(f'({letter})  {heading}', loc='left', fontweight='semibold', fontsize=10.5)
        for j,(level,side) in enumerate(conditions):
            points = [float(data[level,side,arm][0][f'{phase}_rms_cm']) for arm in ARMS]
            for h, value in enumerate(points):
                ax.plot(value, yy[j]+(h-1)*.20, marker=MARKERS[h], ms=4.4, mfc='white',
                        mec=COLORS[h], mew=1.2, linestyle='none')
        ax.set_xlim(left=0)
        ax.set_xlim(0,ax.get_xlim()[1]*1.03)
        ax.xaxis.set_major_locator(MaxNLocator(4, min_n_ticks=3))
        ax.grid(axis='x', lw=.5,color='#d5dbdf')
        ax.axhline((yy[4]+yy[5])/2, lw=.7, color='#9da6ab')
        ax.set_xlabel('Lateral RMS (cm)')
        ax.tick_params(axis='y', length=0, pad=6)
        ax.spines['left'].set_visible(False)
    ax = axes[0]
    ax.set_ylim(yy[-1]+.58,-.64)
    labels = []
    for level, side in conditions:
        r = data[level, side, 'RL'][0]
        labels.append(f"{'Left' if side == 'L' else 'Right'}   {format_angle(100*float(r['initial_ey_m']))}  /  {format_angle(float(r['initial_heading_deg']))}°")
    ax.set_yticks(yy,labels)
    ax.text(-.09,1.042,'Turn   $e_{y,0}$ (cm) / $e_{\\psi,0}$',transform=ax.transAxes,ha='right',size=8)
    fig.text(.033,.056,'Mirrored 90° turns, 5.8 m radius, 1.0 m/s and zero lateral force.',color='#464f56',size=8.2)
    fig.text(.033,.025,'Acquisition covers the first 6 s. Turning includes the arc and 6 s after exit. Remaining straight samples form the steady phase.',
             color='#464f56',size=8.2)
    save(fig,'headland90_phase_rms')


def time_figure(data):
    fig=plt.figure(figsize=(9.05,5.08))
    grid=fig.add_gridspec(2,3,width_ratios=(.94,1,1.48),left=.07,right=.977,
                          bottom=.135,top=.833,wspace=.40,hspace=.42)
    path_ax=fig.add_subplot(grid[:,0])
    axes=np.array([[fig.add_subplot(grid[i,j+1]) for j in range(2)] for i in range(2)])
    handles=actor_legend()+[Patch(facecolor=BAND,edgecolor='none',label='Quarter-circle arc')]
    fig.legend(handles=handles,loc='upper center',bbox_to_anchor=(.53,.991),ncol=4,frameon=False,columnspacing=2.1)
    group='away'  # Same two initially diverging poses for all panels.
    for i,side in enumerate(SIDES):
        _,ref,decl = data[group,side,'RL']
        r = decl['radius_m']
        arc_length = np.pi*r/2
        x,y=ref['ref_x_m'],ref['ref_y_m']
        path_ax.plot(x,y,color='#48535c',lw=1.4)
        turn_ticks = np.flatnonzero(np.abs(ref['kappa_per_m']) > 1e-9)
        idx = turn_ticks[len(turn_ticks)//2]
        path_ax.annotate('',xy=(x[idx+1],y[idx+1]),xytext=(x[idx-1],y[idx-1]),
                         arrowprops={'arrowstyle':'-|>', 'color':'#48535c', 'mutation_scale':10, 'lw':1.1})
        path_ax.text(x[-1]-.7,y[-1],f"{'Left' if side=='L' else 'Right'}",ha='right',va='center',fontsize=8.2)
        early,turn=axes[i]
        for j,arm in enumerate(ARMS):
            _,trace,_=data[group,side,arm]
            t,s,e=trace['t_s'],trace['s_truth_m']-decl['lead_in_m'],trace['e_cm']
            start=t<=12
            curved=(s>=-3.3)&(s<=arc_length+8.3)
            early.plot(t[start],e[start],color=COLORS[j],ls=STYLES[j],lw=1.4)
            turn.plot(s[curved],e[curved],color=COLORS[j],ls=STYLES[j],lw=1.4)
        sign='L' if side=='L' else 'R'
        early.set_title(f"({'bd'[i]})  {sign} · Initial response",loc='left')
        turn.set_title(f"({'ce'[i]})  {sign} · Through the turn",loc='left')
        early.set_ylabel('$e_y$ (cm)')
        early.set_xlim(0,12)
        early.set_xticks([0,4,8,12])
        turn.set_xlim(-3,arc_length+8)
        turn.axvspan(0,arc_length,color=BAND,lw=0,zorder=-3)
        for ax in (early,turn):
            ax.grid(axis='y',lw=.5,color='#d4dbe0')
            ax.axhline(0,lw=.55,color='#697278',zorder=0)
    for column in axes.T:
        bound = max(abs(bound) for ax in column for bound in ax.get_ylim())
        for ax in column:
            ax.set_ylim(-bound,bound)
            ax.yaxis.set_major_locator(MaxNLocator(5,symmetric=True))
    axes[1,0].set_xlabel('Time from start (s)')
    axes[1,1].set_xlabel('Distance from arc entry (m)')
    path_ax.set_title('(a)  90° reference paths',loc='left')
    path_ax.set_aspect('equal', adjustable='box')
    path_ax.set_xlabel('Field $x$ (m)')
    path_ax.set_ylabel('Field $y$ (m)')
    path_ax.set_xlim(0,30)
    path_ax.set_xticks([0,10,20,30])
    path_ax.grid(color='#dce0e4',lw=.5)
    path_ax.plot(ref['ref_x_m'][0],ref['ref_y_m'][0],marker='o',mfc='white',mec='#48535c',ms=4)
    path_ax.annotate('Start',xy=(ref['ref_x_m'][0],ref['ref_y_m'][0]),xytext=(1,-11),
                     textcoords='offset points',fontsize=8)
    fig.text(.07,.025,'Initially heading away from the path. Left (+60 cm, +10°), right (−60 cm, −10°).  Radius 5.8 m, speed 1.0 m/s, zero lateral force.',
             size=8,color='#464f56')
    save(fig,'headland90_tracking')


def pulse_figure():
    pulse_dir = OUT / 'turn_pulse'
    design = json.loads((pulse_dir / 'protocol.json').read_text())['cases']
    table = {(r['side'], r['arm'], int(r['force_n'])): r for r in rows(pulse_dir/'metrics.csv')}
    assert len(table) == len(design) == 12
    fig, axes = plt.subplots(2, 2, figsize=(7.7,5.15),sharex=True,sharey=True)
    fig.subplots_adjust(left=.112,right=.975,top=.84,bottom=.178,hspace=.34,wspace=.16)
    fig.legend(handles=actor_legend()+[Patch(facecolor=BAND,label='Force applied')],
               loc='upper center',bbox_to_anchor=(.53,.99),ncol=4,frameon=False)
    amplitudes = []
    for i, side in enumerate(SIDES):
        for j, force in enumerate((1000, -1000)):
            ax = axes[i,j]
            for index, arm in enumerate(ARMS):
                case = next(c for c in design if (c['side'], c['arm'], c['force_n']) == (side, arm, force))
                score = table[side,arm,force]
                file = pulse_dir / 'runs' / case['id'] / 'series.csv'
                paired = OUT / 'runs' / case['zero_id'] / 'series.csv'
                series = rows(file)
                nominal = rows(paired)
                onset = case['onset_s']
                def get_window(trace):
                    return np.array([(float(r['t_s'])-onset,100*float(r['ey_truth_m']))
                                     for r in trace if onset<=float(r['t_s'])<=onset+10])
                measured, baseline = get_window(series), get_window(nominal)
                np.testing.assert_allclose(measured[:,0],baseline[:,0])
                t = measured[:,0]
                diff = measured[:,1] - baseline[:,1]
                amplitudes.append(np.max(np.abs(diff)))
                np.testing.assert_allclose(amplitudes[-1],float(score['incremental_peak_cm']),atol=1e-7)
                ax.plot(t,diff,color=COLORS[index],ls=STYLES[index],lw=1.6)
            title = 'Left' if side == 'L' else 'Right'
            ax.set_title(f"({'abcd'[i*2+j]})  {title} turn, {format_angle(force)} N",loc='left')
            ax.axvspan(0,2,color=BAND,lw=0,zorder=-3)
            ax.axhline(0,color='#697278',lw=.5,zorder=-2)
            ax.grid(axis='y',lw=.55,color='#d5dbdf')
            ax.set_xlim(0,10)
            if j == 0: ax.set_ylabel('Paired $\\Delta e_y$ (cm)')
            if i == 1: ax.set_xlabel('Time from force onset (s)')
    bound = max(amplitudes)*1.1
    axes[0,0].set_ylim(-bound,bound)
    fig.text(.112,.064,'Each trace shows the forced run minus its own zero-force run at the same time.',size=8.3,color='#464f56')
    fig.text(.112,.032,'Mirrored 90° turns, 5.8 m radius, 1.0 m/s. Force is applied on the vehicle lateral axis.',size=8.3,color='#464f56')
    save(fig,'headland90_force_response')


if __name__ == '__main__':
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,
                         'axes.spines.top':False,'axes.spines.right':False,
                         'axes.labelsize':9,'axes.titlesize':10,'axes.titleweight':'semibold',
                         'xtick.labelsize':8.5,'ytick.labelsize':8.5,'axes.edgecolor':'#707a80'})
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pulse',action='store_true',help='Plot the audited force-on/off pairs.')
    if parser.parse_args().pulse:
        pulse_figure()
    else:
        records=load_records()
        phase_figure(records)
        time_figure(records)
