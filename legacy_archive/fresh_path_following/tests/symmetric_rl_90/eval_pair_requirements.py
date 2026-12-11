"""Interpret the two independent phase-RMS goals under hypothetical exact mirror tracking."""
import csv
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'results/symmetric_rl_90/evaluation'
PH='bend_rms_cm'

def main():
    full=(OUT/'phase_scores.csv').exists()
    if full:
        assert (OUT/'tested_policy.json').exists(), 'Require the locked candidate declaration'
    with (OUT/('phase_scores.csv' if full else 'baseline_audit.csv')).open() as f:
        primary=[r for r in csv.DictReader(f) if r['track']=='primary']
    by = {(r['level'],r['side'],r['arm']):r for r in primary}
    assert len(by)==len(primary)==(40 if full else 30)
    rows=[]
    for level in ('small','toward','away','opposite_small','opposite_large'):
        def val(s,a):return float(by[level,s,a][PH])
        left,right=val('L','RL'),val('R','FG')
        mhe_l,mhe_r=val('L','MHE'),val('R','MHE')
        eps_left=1.05*left
        def mode(l): return '<' if right<=l else '<='
        row=dict(level=level,left_initial_ey_m=by[level,'L','RL']['initial_ey_m'],
                 left_initial_heading_deg=by[level,'L','RL']['heading_deg'],left_m_s04_bend_cm=left,
                 right_fixed_bend_cm=right,common_limit_cm=min(left,right),relation=mode(left),
                 common_limit_if_left_within_5pct_cm=min(eps_left,right),relation_if_left_within_5pct=mode(eps_left),
                 left_teacher_bend_cm=mhe_l,right_teacher_bend_cm=mhe_r,
                 teacher_left_minus_m_s04_cm=mhe_l-left,right_fixed_minus_teacher_cm=right-mhe_r,
                 teacher_excess_left_percent=(mhe_l/left-1)*100,
                 extra_left_reduction_needed_vs_teacher_pct=max(0.,(1-left/mhe_l)*100),
                 teacher_mirrored_rms_difference_cm=abs(mhe_l-mhe_r),
                 teacher_right_strict_win=mhe_r<right,teacher_left_preserves=mhe_l<=left,
                 teacher_meets_both=mhe_l<=left and mhe_r<right,
                 teacher_meets_both_if_left_within_5pct=mhe_l<=eps_left and mhe_r<right)
        if full:
            cl,cr=val('L','NEW'),val('R','NEW')
            row.update(candidate_left_cm=cl,candidate_right_cm=cr,candidate_left_preserves=cl<=left,
                       candidate_right_strict_win=cr<right,candidate_meets_both=cl<=left and cr<right,
                       candidate_meets_both_if_left_within_5pct=cl<=eps_left and cr<right,
                       candidate_mirror_rms_difference_cm=abs(cl-cr))
        rows.append(row)
    f=OUT/'pair_requirements.csv';tmp=OUT/'pair_requirements.partial'
    with tmp.open('w',newline='') as s:
        w=csv.DictWriter(s,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    tmp.replace(f)
    print('Teacher simultaneous pass',sum(r['teacher_meets_both'] for r in rows),'of',len(rows))
if __name__=='__main__':main()
