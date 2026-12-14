from data9 import *
def plan():
    qs=[]
    for q in jobs('prefix'):
        if (q['route'],q['seed']) not in [(8613883,1517887),(7599821,1302539)]:continue
        for m in ['sync','body','history','direct','smooth','pure']:
            qs.append(dict(q,archive=q['cohort'],mode=m,cohort='dev'))
    assert len(qs)==48
    put('dev.json',json.dumps(qs,indent=1)+'\n')
if __name__=='__main__':plan()
