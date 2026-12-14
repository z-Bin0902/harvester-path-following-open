"""Use exactly the V8 definitions of a trip and the common checks of actions and state."""
from data9 import *
def build():
    s=(B/'audit8.py').read_text().replace('from predict8 import inspect,speedcheck','from precheck9 import inspect')
    s=once(s,"    if 'trackSpeed' in d:speedcheck(d,q['mode'])\n","")
    s=once(s,'    inspect(q,d,idx[(idx>=21)&(idx<n)])','    d["checked9"]=inspect(q,d,idx[(idx>=21)&(idx<n)])')
    r=(B/'results8.py').read_text()
    put('common9.py',s+'\nfrom branches import reversal\n'+r[r.index('def one_trip'):r.index('def study(')])
if __name__=='__main__':build()
