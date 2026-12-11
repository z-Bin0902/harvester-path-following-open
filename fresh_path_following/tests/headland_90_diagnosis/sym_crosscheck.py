"""Compare both policies at both integration step caps on the away-facing pair."""
from sym_refine import FINE, IDS, SC, OUT, run, score, put
from sym_score import BASE

def main():
    put(FINE/'crosscheck_protocol.json',dict(ids=IDS,step_s=.005,policy='unchanged frozen M-s04',
        comparison='2 policies x 2 maximum solver steps on the same mirrored away-facing initial poses'))
    raw=run(.005,frozen=True)
    rows=[]
    for model,prefix,geometry,step in [('frozen','',BASE,.01),('frozen','RAW_',raw,.005),
                                        ('projected','SYM_',OUT,.01),('projected','SYM_',FINE/'0.005',.005)]:
        row=dict(policy=model,**score(step,geometry,prefix))
        rows.append(row)
    SC['LIB']['write'](FINE/'policy_by_grid.csv',rows)

if __name__=='__main__':
    main()
