"""E1 freeze evaluation (docs/MHE_MPC_FIX_E1_PROTOCOL.md section 3). Read-only on the C1 records.

Usage: e1_criteria.py <fresh_path_following root>
Reuses tests/mpc_confirm_c1/c1_metrics.py unchanged (case, safe, windows); only its record lookup is redirected so
that mp5h_k3_s16 (and the MPG 2.0 m/s alias of it) reads the E1 target rerun. Writes criteria.json and
comparison.csv into the E1 results; nothing is written into the C1 results.
"""
import csv, importlib.util, json, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
OUT = ROOT / 'results/mhe_mpc_fix_e1_20261104'
C1 = ROOT / 'results/mpc_confirm_c1_20261028'
spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
sys.argv = argv
c1_record = cm.record


def record(arm, lv, n):
    d, alias = c1_record(arm, lv, n)
    return (OUT / 'target', alias) if d.name == 'mp5h_k3_s16' else (d, alias)


def main():
    old = {(a, lv, n): cm.case(a, lv, n) for a in cm.ARMS for lv in cm.LEVELS for n in range(1, 17)}
    cm.record = record
    new = {(a, lv, n): cm.case(a, lv, n) for a in cm.ARMS for lv in cm.LEVELS for n in range(1, 17)}
    rows = [r for r in new.values() if r is not None]
    runs = [r for r in rows if not r['rule_alias']]
    full = lambda k, a, lv, n: k[(a, lv, n)]['full_rmse_m']
    rel = lambda k, a, b, lv: 100 * cm.mean([full(k, a, lv, n) / full(k, b, lv, n) - 1 for n in range(1, 17)])
    reg = json.loads((C1 / 'regression_summary.json').read_text())
    run = json.loads((OUT / 'run_summary.json').read_text())
    steps = {s['step']: s for s in run['steps']}
    c = {'rows': len(rows), 'complete': len(rows) == 320, 'runs': len(runs),
         'runs_safe': sum(1 for r in runs if cm.safe(r)),
         'runs_unsafe': [f"{r['arm']}|{r['level']}|{r['scene']}" for r in runs if not cm.safe(r)],
         'replaced_records': sorted({f"{a}|{lv}|{n}" for (a, lv, n), r in new.items() if r and r['record'] == 'target'}),
         'c1_regression_passed': reg.get('passed') is True,
         'e1_regressions_passed': all(steps.get(k, {}).get('passed') is True for k in ('reg_off', 'reg_on'))}
    c['mpg_vs_mp5h_pct'] = {lv: rel(new, 'MPG', 'MP5H', lv) for lv in cm.LEVELS}
    c['mpg_vs_mp5h_pct_c1'] = {lv: rel(old, 'MPG', 'MP5H', lv) for lv in cm.LEVELS}
    for name, a, b in (('mpg_vs_fg_pct', 'MPG', 'FG'), ('mp5h_vs_f_pct', 'MP5H', 'F')):
        c[name] = {lv: rel(new, a, b, lv) for lv in cm.LEVELS}
        c[name + '_c1'] = {lv: rel(old, a, b, lv) for lv in cm.LEVELS}
    c['gate_regression'] = c['c1_regression_passed'] and c['e1_regressions_passed']
    c['gate_safe'] = c['runs'] == 280 and c['runs_safe'] == 280
    c['gate_no_level_worse'] = c['complete'] and all(v <= 0 for v in c['mpg_vs_mp5h_pct'].values())
    c['freeze'] = bool(c['gate_regression'] and c['gate_safe'] and c['gate_no_level_worse'])
    keys = ('full_rmse_m', 'initial_rms_m', 'straight_rms_m', 'bend_rms_m', 'peak_m', 'command_tv_deg_s',
            'mpc_solve_p95_s', 'mpc_solve_max_s', 'fallback_count', 'fault_count', 'violations', 'outcome')
    target = {'E1 MP5H (retry)': new[('MP5H', 'K3', 16)], 'C1 MP5H': old[('MP5H', 'K3', 16)],
              'C1 F': old[('F', 'K3', 16)]}
    c['target_comparison'] = {k: {m: r.get(m) for m in keys} for k, r in target.items()}
    c['conclusion_allowed'] = False
    (OUT / 'criteria.json').write_text(json.dumps(c, indent=2, ensure_ascii=False) + '\n')
    with (OUT / 'comparison.csv').open('w', newline='') as f:
        w = csv.writer(f); w.writerow(['run'] + list(keys))
        for k, r in target.items():
            w.writerow([k] + [r.get(m) for m in keys])
    print(json.dumps({k: c[k] for k in ('runs', 'runs_safe', 'runs_unsafe', 'replaced_records', 'gate_regression',
                                         'gate_safe', 'gate_no_level_worse', 'freeze')}, indent=1))
    print(json.dumps(c['target_comparison'], indent=1))


if __name__ == '__main__':
    main()
