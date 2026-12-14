from data10 import *
def build():
    s=(H/'+latent10/update.m').read_text()
    s=s[:s.index('rho=[.25')]+'\n'+(H/'basis.inc').read_text()+s[s.index('A=rl.bank;'):]
    s=once(s,"q'*(G\\q)","q'*Vinv*q")
    s=once(s,"DN=D+B'*dq;","DN=D+B'*dq;\n    if tag~=\"coupled\", DN(4:5,:)=0;end")
    s=once(s,'if ng && tag~="held"','if tag~="static"')
    s=s.replace('if tag~="coupled",','if ~any(tag==["coupled","coupledTwice"]),')
    put('+observer10/update.m',s)
    s=(H/'+latent10/Policy.m').read_text().replace('latent10.update','observer10.update').replace('["repeat","twice"]','["repeat","repeatObs","coupledTwice"]')
    put('+observer10/Policy.m',s)
    s=(H/'trial10.m').read_text().replace('trial10(','trialobs(').replace('latent10.Policy','observer10.Policy')
    put('trialobs.m',s)
    s=(H/'batch10.m').read_text().replace('batch10(','batchobs(').replace('trial10(','trialobs(')
    put('batchobs.m',s)
    qs=[]
    for q in jobs('dev'):
        if q['mode']=='drive':
            for m in ['observer','coupled','simple','bank','repeatObs','static']:qs.append(dict(q,cohort='refine',mode=m))
    writejobs('refine',qs)
if __name__=='__main__':build()
