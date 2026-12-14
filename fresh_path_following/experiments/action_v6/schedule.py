from build6 import *
sys.path.insert(0,str(M))
from plan import task
def schedule(name,R,S,cases):
    q=[]
    for r in R:
        for p,methods in cases.items():
            for s in S:
                for m in methods:
                    j=task(name,r,s,p,m)
                    if m not in ('adaptive','context','anchor','v4','freeze','fixed','mhe','step'):j['rule']='adaptive'
                    if m.endswith('_nv'):j['stopValue']=0
                    q.append(j)
    put(name+'.json',json.dumps(q,indent=1)+'\n')
    print(name,len(q))
if __name__=='__main__':
    schedule('pilot',[947243,602317,511733],[213019],dict.fromkeys(('ABA','BAB','mix'),['adaptive','anchor','local','cloud','delay','none','info','localFree','allFree','noneFree','halfway','cloudFree']))
