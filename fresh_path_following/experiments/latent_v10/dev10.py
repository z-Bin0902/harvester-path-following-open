from data10 import *
def dev():
    qs=[]
    for k,roads,patterns in [('short',[10300340,10510045],['ABA','BAB']),('stress',[10510045,10615471],['AHA']),('mirror',[9510320,9405060],['BABABABABAB']),('long',[9615343,9510320],['ABABABABABA'])]:
        for q in oldjobs(k):
            if q['route'] not in roads or q['mode']!='sync' or q['pattern'] not in patterns:continue
            if k=='short' and q['seed']!=1820183:continue
            if k=='stress' and q['seed'] not in [1870049,1842893]:continue
            if k=='mirror' and q['seed']!=1783027:continue
            if k=='long' and q['seed']!=1746277:continue
            for m in ['drive','single','zero','twice','held','global']:qs.append(dict(q,archive=k,cohort='dev',mode=m))
    writejobs('dev',qs)
if __name__=='__main__':dev()
