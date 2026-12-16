"""Test unobservable loss of short pulses. Distinguish timing grid from plant threshold."""
from lock import *
def minimum_build():
    p=H/'build'
    src=(p/'locked.hpp').read_text()
    before='double(5*j<c.ms?c.side:0)'
    assert src.count(before)==1
    (p/'dead.hpp').write_text(src.replace(before,'double(c.ms>=40 && 5*j<c.ms?c.side:0)'))
    main=(p/'lockedfree.cpp').read_text().replace('"locked.hpp"','"dead.hpp"')
    (p/'deadfree.cpp').write_text(main)
    subprocess.run([os.getenv('CXX','clang++'),'-std=c++17','-O3','-I.','build/deadfree.cpp','-o','build/deadfree'],cwd=H,check=True)
def generate_checks(batch):
    if batch=='locklit':
        for q in read('literature'):
            if q['mode'] in ('colearn','twist','valvepd','pursuit'):
                m=q['mode']
                yield dict(q,batch=batch,mode='unscaled' if m=='colearn' else m,proxy=m,sim='lockedfree')
    else:
        for q in read('locked'):
            if q['mode']=='unscaled':
                yield dict(q,batch=batch,sim='deadfree',mode='blind')
                yield dict(q,batch=batch,sim='deadfree',q=40,mode='grid40')
                yield dict(q,batch=batch,sim='lockedfree',q=40,mode='control40')
if __name__=='__main__':
    minimum_build()
    for b in ('minimum','locklit'):
        data=list(generate_checks(b))
        (H/(b+'.json')).write_text(json.dumps(data,indent=1)+'\n')
        if os.getenv('PREPARE')!='1':
            with ThreadPoolExecutor(max_workers=6) as pool:list(pool.map(runlocked,data))
