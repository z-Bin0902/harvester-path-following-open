from plan12 import *
if __name__=='__main__':
    issue('test',design(),['separate','linked','freeze','split','meanrisk','kinematic'])
    # All three original wave failures plus the remaining nine controls.
    issue('repeat',(dict(cohort='wave',route=r,pattern='AHA',seed=s,rollPhase=0,gradePhase=0,mirror=False,anti=False,
         scene='r'+str(r)) for r in (22000024,22152802,22301706,22450534)
         for s in (3200051,3200069,3200101)),['linked','separate','split','meanrisk'])
