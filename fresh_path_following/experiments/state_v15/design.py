"""Use the same route geometry, starts, disturbances and miss schedule."""
from run import *
complete=['fixed','window','online','adaptive','gate4','novalue','freeze','state']
def setup(b):
    for q in json.loads((V/(('fresh' if b=='drift' else b)+'.json')).read_text()):
        if q['mode']!='online':continue
        modes=complete if b in ('wide','tight') else ['state','online','freeze']
        for m in modes:
            yield dict(q,mode=m,batch=b,probe=int(m=='state'),alt=2 if b=='drift' else q.get('alt',0))
if __name__=='__main__':
    for b in ('wide','tight','straight','fast','hold','fresh','alternate','drift'):
        save_manifest(b,setup(b))
