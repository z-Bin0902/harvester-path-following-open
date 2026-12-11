"""Read-only analysis of PM1 (docs/RL_PLANT_MISMATCH_PM1_PROTOCOL.md).

Usage: pm1_metrics.py <fresh_path_following root> <PM1 results dir>
Descriptive comparison only (no go/no-go). Arms: RL (M-s04), MHE (MPG at <= 1.25 m/s, MP5H at 2.0 m/s), F, FG
(F record at 2.0 m/s) and FIXED (better of F and FG by the 16-scene mean full RMS, per condition, J1 rule).
K0 references: R4 roll_M_s04 for RL, C1 K0 records for the MPC arms. Truth e_y from series.csv (Analysis only);
windows and the safety definition as in C1 (tests/mpc_confirm_c1/c1_metrics.py, imported read-only).
Writes comparison.json, comparison.csv and the figure tables into the PM1 results directory.
"""
import csv, importlib.util, json, math, os, sys
from pathlib import Path

ROOT, OUT = Path(sys.argv[1]), Path(sys.argv[2])
spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
sys.argv = argv
R4 = ROOT / 'results/rl_bc_coverage_r4_20261112/roll_M_s04'
C1 = ROOT / 'results/mpc_confirm_c1_20261028/matrix'
SPEEDS = (.8, 1.0, 1.25, 2.0)
SCENES = range(1, 17)
CONDS = ('K0', 'P1', 'P2')
ARMS = ('RL', 'MHE', 'F', 'FG')
WINDOWS = ('initial', 'straight', 'bend')


def run_name(arm, n):
    fast = cm.SPEED[n] > 1.5
    return {'RL': 'rl', 'MHE': 'mp5h' if fast else 'mpg', 'F': 'f', 'FG': 'f' if fast else 'fg'}[arm]


def record_dir(cond, arm, n):
    a = run_name(arm, n)
    if cond == 'K0':
        return R4 / f'c1_s{n:02d}' if arm == 'RL' else C1 / f'{a}_k0_s{n:02d}'
    return OUT / 'matrix' / f'{cond.lower()}_{a}_s{n:02d}'


def load(cond, arm, n):
    d = record_dir(cond, arm, n)
    row = {'condition': cond, 'arm': arm, 'scene': n, 'speed_mps': cm.SPEED[n], 'path': cm.PATH[n],
           'record': os.path.relpath(d, ROOT), 'rule_alias': arm == 'FG' and cm.SPEED[n] > 1.5, 'present': False}
    p = d / 'summary.json'
    if not p.exists():
        return row
    s = json.loads(p.read_text())
    row.update(present=True, execution_status=s.get('execution_status'), analysis_status=s.get('analysis_status'),
               outcome=s.get('outcome'), fault_count=s.get('fault_count') or 0, fallback_count=s.get('fallback_count') or 0,
               violations=sum((s.get(v) or 0) for v in cm.VIOLATIONS),
               full_cm=100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None,
               peak_cm=100 * s['peak_m'] if s.get('peak_m') is not None else None,
               command_tv_deg_s=s.get('command_tv_deg_s'), mpc_solve_max_s=(s.get('mpc_solve') or {}).get('max_s'),
               wall_seconds=s.get('wall_seconds'), termination=s.get('termination'))
    if cond != 'K0':
        w = s.get('wiring') or {}
        sc = s.get('steer_check') or {}
        row.update(wiring_passed=w.get('passed'), steer_substantive=sc.get('substantive_excursions'),
                   steer_worst_dip_degps=sc.get('worst_dip_degps'), steer_resid_max_degps2=sc.get('resid_max_degps2'))
    if (d / 'series.csv').exists():
        for k, v in cm.windows(d / 'series.csv').items():
            if k[:-6] in WINDOWS:
                row[f'{k[:-6]}_cm'] = 100 * v
    row['safe'] = (row['execution_status'] == 'COMPLETED' and row['outcome'] == 'SUCCESS' and row['fault_count'] == 0
                   and row['fallback_count'] == 0 and row['violations'] == 0)
    return row


ROWS = {(c, a, n): load(c, a, n) for c in CONDS for a in ARMS for n in SCENES}


def usable(r, key='full_cm'):
    return r.get('present') and r.get(key) is not None and r[key] == r[key]


def mean(v):
    v = [x for x in v if x is not None and x == x]
    return sum(v) / len(v) if v else None


def mean_full(c, a):
    v = [ROWS[c, a, n]['full_cm'] for n in SCENES if usable(ROWS[c, a, n])]
    return (sum(v) / len(v) if v else None), len(v)


def fixed_choice(c):
    f, nf = mean_full(c, 'F'); g, ng = mean_full(c, 'FG')
    if nf < 16 and ng < 16:
        return None
    if ng < 16:
        return 'F'
    if nf < 16:
        return 'FG'
    return 'FG' if g <= f else 'F'


CHOICE = {c: fixed_choice(c) for c in CONDS}


def row(c, a, n):
    if a == 'FIXED':
        return ROWS[c, CHOICE[c], n] if CHOICE[c] else {'present': False}
    return ROWS[c, a, n]


def gap(ca, aa, cb, ab, scenes=SCENES, key='full_cm'):
    pairs = [(row(ca, aa, n)[key], row(cb, ab, n)[key]) for n in scenes
             if usable(row(ca, aa, n), key) and usable(row(cb, ab, n), key)]
    if not pairs:
        return {'pct': None, 'scenes': 0, 'better': None}
    return {'pct': 100 * sum(x / y - 1 for x, y in pairs) / len(pairs), 'scenes': len(pairs),
            'better': sum(1 for x, y in pairs if x < y)}


def full_gap(ca, aa, cb, ab):
    g = gap(ca, aa, cb, ab)
    g['by_speed'] = {str(sp): gap(ca, aa, cb, ab, [n for n in SCENES if cm.SPEED[n] == sp])['pct'] for sp in SPEEDS}
    g['windows'] = {w: gap(ca, aa, cb, ab, key=f'{w}_cm')['pct'] for w in WINDOWS}
    return g


def arm_stats(c, a):
    rr = [row(c, a, n) for n in SCENES]
    pres = [r for r in rr if r.get('present')]
    out = {'record_arm': CHOICE[c] if a == 'FIXED' else a, 'present': len(pres),
           'completed': sum(1 for r in pres if r['execution_status'] == 'COMPLETED'),
           'safe': sum(1 for r in pres if r['safe']), 'violations': sum(r['violations'] for r in pres),
           'fault': sum(r['fault_count'] for r in pres), 'fallback': sum(r['fallback_count'] for r in pres),
           'mean_full_cm': mean(r.get('full_cm') for r in pres),
           'max_peak_cm': max((r['peak_cm'] for r in pres if r.get('peak_cm') is not None), default=None),
           'mean_command_tv_deg_s': mean(r.get('command_tv_deg_s') for r in pres),
           'mpc_solve_max_s': max((r['mpc_solve_max_s'] for r in pres if r.get('mpc_solve_max_s') is not None), default=None),
           'window_mean_cm': {w: mean(r.get(f'{w}_cm') for r in pres) for w in WINDOWS},
           'by_speed_mean_full_cm': {str(sp): mean(r.get('full_cm') for r in pres if r['speed_mps'] == sp) for sp in SPEEDS}}
    if c != 'K0':
        out['wiring_failed'] = sum(1 for r in pres if r.get('wiring_passed') is not True)
        out['steer_substantive_runs'] = sum(1 for r in pres if (r.get('steer_substantive') or 0) > 0)
    return out


res = {'fixed_choice': CHOICE, 'conclusion_allowed': False, 'conditions': {}, 'degradation_vs_own_k0': {}}
for c in CONDS:
    res['conditions'][c] = {
        'arms': {a: arm_stats(c, a) for a in ARMS + ('FIXED',)},
        'rl_vs_mhe': full_gap(c, 'RL', c, 'MHE'), 'rl_vs_fixed': full_gap(c, 'RL', c, 'FIXED'),
        'rl_vs_f': full_gap(c, 'RL', c, 'F'), 'mhe_vs_fixed': full_gap(c, 'MHE', c, 'FIXED')}
for c in ('P1', 'P2'):
    res['degradation_vs_own_k0'][c] = {a: full_gap(c, a, 'K0', a) for a in ARMS + ('FIXED',)}
unsafe = [ROWS[c, a, n] for c in ('P1', 'P2') for a in ARMS for n in SCENES
          if ROWS[c, a, n].get('present') and not ROWS[c, a, n]['rule_alias'] and not ROWS[c, a, n]['safe']]
res['unsafe_runs'] = unsafe
res['steer_substantive_runs'] = [ROWS[c, a, n]['record'] for c in ('P1', 'P2') for a in ARMS for n in SCENES
                                 if not ROWS[c, a, n]['rule_alias'] and (ROWS[c, a, n].get('steer_substantive') or 0) > 0]
(OUT / 'comparison.json').write_text(json.dumps(res, ensure_ascii=False, indent=2) + '\n')

keys = sorted({k for r in ROWS.values() for k in r})
with (OUT / 'comparison.csv').open('w', newline='') as f:
    wr = csv.DictWriter(f, fieldnames=keys); wr.writeheader()
    for k in sorted(ROWS):
        wr.writerow(ROWS[k])


def num(x):
    return 'NaN' if x is None else repr(float(x))


with (OUT / 'fig_means.csv').open('w') as f:
    f.write('condition,RL,MHE,FIXED\n')
    for c in CONDS:
        A = res['conditions'][c]['arms']
        f.write(f"{c},{num(A['RL']['mean_full_cm'])},{num(A['MHE']['mean_full_cm'])},{num(A['FIXED']['mean_full_cm'])}\n")
with (OUT / 'fig_speed_gap.csv').open('w') as f:
    f.write('speed,K0,P1,P2\n')
    for sp in SPEEDS:
        f.write(f'{sp},' + ','.join(num(res['conditions'][c]['rl_vs_mhe']['by_speed'][str(sp)]) for c in CONDS) + '\n')
with (OUT / 'fig_degradation.csv').open('w') as f:
    f.write('arm,P1,P2\n')
    for a in ('RL', 'MHE', 'FIXED'):
        f.write(f'{a},' + ','.join(num(res['degradation_vs_own_k0'][c][a]['pct']) for c in ('P1', 'P2')) + '\n')
with (OUT / 'fig_traces.csv').open('w') as f:
    f.write('condition,scene,arm,series\n')
    for c in ('K0', 'P1', 'P2'):
        for n in (15, 16):
            for a in ('RL', 'MHE', 'FIXED'):
                r = row(c, a, n)
                if r.get('present') and (ROOT / r['record'] / 'series.csv').exists():
                    f.write(f"{c},{n},{a},{r['record']}/series.csv\n")

brief = {c: {'fixed': CHOICE[c], **{a: res['conditions'][c]['arms'][a]['mean_full_cm'] for a in ('RL', 'MHE', 'FIXED')},
             'rl_vs_mhe': res['conditions'][c]['rl_vs_mhe']['pct'], 'rl_vs_fixed': res['conditions'][c]['rl_vs_fixed']['pct']}
         for c in CONDS}
print('METRICS ' + json.dumps(brief), flush=True)
