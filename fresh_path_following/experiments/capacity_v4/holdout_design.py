"""Fixed evaluation set. No look at generated roads before registration."""
from design import *
ROUTES=[466749,511733,557173,602317,697271,748919,816521,947243]
SEEDS=[213019,270371,302563]
TEST=['hull','gservo','joint','mhe','half','online','fixed','progress','hull_anti','time',
      'gservo_10','gservo_60','gservo_r60','gservo_v60','gservo_nv',
      'gmirror','servo','gcoord','gused','gnominal','gservo2']
def task(r,s,m):
    q=job('test',r,s,m)
    if m in ['gservo_10','gservo_60']:q['budget']=int(m.split('_')[1])*5
    if m=='gservo_r60':q['stopResponse']=300
    if m=='gservo_v60':q['stopValue']=300
    if m=='gservo_nv':q['stopValue']=0
    if m=='time':q['refNom']=1.985
    return q
if __name__=='__main__':
    manifest('holdout',[task(r,s,m) for r in ROUTES for m in TEST for s in SEEDS])
