"""Supplement the predeclared local window with the common scored time through path completion."""
import csv
from pathlib import Path

OUT = Path(__file__).resolve().parents[2]/'results/force_switch_20261127'

def table(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))

def curve(folder):
    rows = table(folder/'series.csv')
    return {round(float(r['t_s']), 7): (100*float(r['ey_truth_m']),float(r['s_truth_m'])) for r in rows}

def main():
    records=[]
    for p in table(OUT/'pulse_metrics.csv'):
        forced=curve(OUT/'runs'/p['id'])
        zero=curve(OUT/'runs'/p['baseline_id'])
        times=sorted(t for t in forced.keys() & zero.keys() if t>=float(p['onset_s']))
        all_forced=sorted(t for t in forced if t>=float(p['onset_s']))
        assert times and all(abs(round(t/.2)*.2-t)<1e-6 for t in times)
        peak=max(all_forced,key=lambda t: abs(forced[t][0]))
        inc=max(times,key=lambda t: abs(forced[t][0]-zero[t][0]))
        nominal=max(times,key=lambda t:abs(zero[t][0]))
        records.append(dict(id=p['id'],arm=p['arm'],scene=p['scene'],force_n=p['force_n'],pulse_phase=p['pulse_phase'],
                            start_s=times[0],paired_end_s=times[-1],forced_end_s=all_forced[-1],
                            absolute_peak_cm=abs(forced[peak][0]),absolute_peak_s=peak,
                            baseline_peak_cm=abs(zero[nominal][0]),incremental_peak_cm=abs(forced[inc][0]-zero[inc][0]),
                            incremental_peak_s=inc,station_at_incremental_peak_m=forced[inc][1],
                            event_window_end_s=p['followup_end_s'],event_incremental_peak_cm=p['incremental_peak_cm']))
    with (OUT/'after_onset_to_end.csv').open('w') as stream:
        out=csv.DictWriter(stream,fieldnames=list(records[0]));out.writeheader();out.writerows(records)
if __name__=='__main__':
    main()
