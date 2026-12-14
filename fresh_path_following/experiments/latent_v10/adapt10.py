from data10 import *
s=(Q/'common9.py').read_text().replace('from precheck9 import inspect','from state10 import inspect')
s=s.replace("turns[h][z]", "turns[h].get(z,np.nan)")
s=s.replace("        ds=s[start:]-s[start]",'''        if start>=len(t):
            assert not o['complete']
            ev.append(l);continue
        ds=s[start:]-s[start]''')
s=s.replace("        assert (np.diff(ds[:np.searchsorted(ds,30)+1])>0).all()", "        if o['complete']:assert (np.diff(ds[:np.searchsorted(ds,30)+1])>0).all()")
s=s.replace("case[u]=ev[0][u]","case[u]=ev[0].get(u,np.nan)")
put('common10.py',s)
r=(Q/'score9.py').read_text().replace('from data9 import *','from data10 import *').replace('from common9','from common10')
r=r[:r.index("        origin=tag.copy()")]+r[r.index('        files.append'):]
r=r.replace("cases.append(case)","""if 'archive' in q:case['archive']=q['archive']
        cases.append(case)""").replace("['dev','short','long','mirror','stress']","['dev','refine','short','long','mirror','stress']")
put('score10.py',r)
