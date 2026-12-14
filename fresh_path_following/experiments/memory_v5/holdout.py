"""Test manifest. No generated paths or held-out runs are read here."""
from plan import *
ROUTES=[1031243,1094117,1132741,1213877,1307179,1433251,1576981,1691993]
SEEDS=[327673,351061,381937]
CORE=['v4','freeze','context','adaptive','step','short','anchor','dual','read']
ARMS={'ABA':CORE,'BAB':CORE,'mix':CORE+['fixed','mhe','novalue'],'AAA':['v4','adaptive','anchor'],'ACA':['v4','adaptive','anchor','step']}
def study():
    q=[]
    for r in ROUTES:
        for p,modes in ARMS.items():
            for m in modes:
                for s in SEEDS:
                    j=task('test',r,s,p,m)
                    if m=='novalue':j.update(rule='anchor',stopValue=0)
                    q.append(j)
    f=H/'test.json';x=json.dumps(q,indent=1)+'\n'
    if f.exists():assert f.read_text()==x
    else:f.write_text(x)
    print(len(q),'scheduled closed-loop runs')
if __name__=='__main__':study()
