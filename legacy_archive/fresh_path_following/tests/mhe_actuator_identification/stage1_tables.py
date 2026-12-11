"""Read-only: print Markdown tables of the stage-1 results for the report."""
from pathlib import Path
import json
import sys

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/mhe_actuator_identification_stage1_20261023'


def read(p):
    return json.loads(Path(p).read_text())


def unit_tables(attempt):
    s = read(OUT / attempt / 'unit_summary.json')
    res = {r['id']: r for r in s['results']}
    print(f"## {attempt}: all_passed={s['all_passed']}\n")
    print('| 测试 | 通过 | 用时 s |\n|---|---|---|')
    for k in ['U1', 'U2', 'U3', 'U4']:
        print(f"| {k} | {res[k]['passed']} | {res[k]['seconds']:.1f} |")
    u1 = res['U1']['detail']
    if u1:
        print('\nU1 逐项：')
        for k, v in u1.items():
            if isinstance(v, dict) and 'bitwise_equal' in v:
                print(f"- {k}: bitwise_equal={v['bitwise_equal']}, max_abs_difference={v['max_abs_difference']}")
        print(f"- core RTI ticks: {sum(u1.get('core_modes', []))}/{len(u1.get('core_modes', []))};"
              f" MHE replay vs record max |Δ| = {u1.get('mhe_replay_vs_record_max_abs')}")
    u2 = res['U2']['detail']
    if u2:
        print('\nU2：')
        for s2 in u2['suites']:
            print(f"- {s2['suite']}: {s2['passed']}/{s2['tests']} failed={s2['failed']}")
    u3 = res['U3']['detail']
    if u3:
        print('\n| U3 情形 | 真值 ωn / ζ / 零偏° | 估计 ωn / ζ / 零偏° | 拟合 RMS° | 更新次数 | 通过 |\n|---|---|---|---|---|---|')
        for c in u3['cases']:
            truth = ' / '.join('—' if v is None else f'{v:.3g}' for v in
                               (c['truth_wn'], c['truth_zeta'], c['truth_offset_deg']))
            f3 = lambda v: '—' if v is None else f'{v:.3f}'
            print(f"| {c['name']} | {truth} | {f3(c['wn'])} / {f3(c['zeta'])} / {f3(c['offset_deg'])} | "
                  f"{f3(c['fit_rms_deg'])} | {c['updates']} | {c['passed']} |")
        t = u3['timing']
        print(f"\nU6：{t['attempts']} 次拟合，中位 {t['median_ms']:.1f} ms，P95 {t['p95_ms']:.1f} ms，最大 {t['max_ms']:.1f} ms")
    u4 = res['U4']['detail']
    if u4:
        j, p, d, f = u4['jacobian'], u4['prediction'], u4['damping'], u4['feasibility']
        print(f"\nU4① Jacobian max rel diff {j['max_relative_difference']:.2e} passed={j['passed']}")
        print(f"U4② arc ticks {p['arc_ticks']}: ey RMSE first {p['first_ey_rmse_m']:.4f} m, second "
              f"{p['second_ey_rmse_m']:.4f} m, ratio {p['ratio']:.3f}; δ RMSE first {p['first_delta_rmse_deg']:.3f}°, "
              f"second {p['second_delta_rmse_deg']:.3f}°; all ticks first {p['all_first_ey_rmse_m']:.4f} / "
              f"second {p['all_second_ey_rmse_m']:.4f} m; passed={p['passed']}")
        if 'identified_parameters' in p:
            q = p['identified_parameters']
            print(f"   report-only identified (wn {q['wn']:.3f}, zeta {q['zeta']:.3f}): arc ey RMSE "
                  f"{p['identified_ey_rmse_m']:.4f} m, δ RMSE {p['identified_delta_rmse_deg']:.3f}°")
        print('\n| 速度 m/s | Plant ωn | 一阶阻尼 | 一阶谱半径 | 二阶阻尼 | 二阶谱半径 |\n|---|---|---|---|---|---|')
        for r in d['rows']:
            print(f"| {r['speed_mps']} | {r['plant_wn']} | {r['first_damping']:.3f} | {r['first_radius']:.3f} | "
                  f"{r['second_damping']:.3f} | {r['second_radius']:.3f} |")
        print(f"U4③ passed={d['passed']}")
        print(f"U4④ ticks {f['ticks']}, RTI {f['rti_ticks']}, exitflag=1 {f['exitflag_one']}/50, "
              f"max|u| {f['max_abs_command_deg']:.2f}°, max step {f['max_step_deg']:.3f}°, passed={f['passed']}")
    for k in ['U1', 'U2', 'U3', 'U4']:
        if res[k]['error']:
            print(f"\n{k} error:\n{res[k]['error'][:3000]}")


def r1_tables():
    if not (OUT / 'r1_summary.json').exists():
        return
    s = read(OUT / 'r1_summary.json')
    print(f"\n## R1 all_passed={s['all_passed']} protected_unchanged={s['protected_unchanged']} "
          f"total {s['total_wall_seconds']:.0f}s\n")
    print('| 组 | 状态 | 终止 | 拍数 | ey RMSE m | max|ey| m | max|u|° | 非 1 退出 | 用时 s | 通过 |\n|---|---|---|---|---|---|---|---|---|---|')
    for arm in ['a', 'd', 'a_prime', 'd_prime']:
        p = OUT / f'r1_{arm}' / 'summary.json'
        if not p.exists():
            print(f'| {arm} | 无 summary | | | | | | | | |')
            continue
        c = read(p)
        if c['execution_status'] != 'COMPLETED':
            print(f"| {arm} | {c['execution_status']} | {c.get('exception', {}).get('message', '')} | | | | | | | False |")
            continue
        print(f"| {arm} | {c['execution_status']} | {c['termination']} | {c['ticks']} | {c['ey_rmse_m']:.4f} | "
              f"{c['ey_max_abs_m']:.4f} | {c['max_abs_command_deg']:.2f} | {c['qp_exitflag_not_one']} | "
              f"{c['wall_seconds']:.1f} | {c['passed']} |")
        if 'regression' in c:
            print(f"  regression: {c['regression']}")
        if 'identification' in c:
            print(f"  identification: {c['identification']}")


if __name__ == '__main__':
    unit_tables(sys.argv[1] if len(sys.argv) > 1 else 'unit_attempt_01')
    r1_tables()
