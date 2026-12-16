from supplement import *
def lockbuild():
    p=H/'build'
    s=(H/'hydraulic.hpp').read_text()
    s=s.replace('double wl=1-left,wr=1-right;', '''double wl=l?0.:1-left,wr=r?0.:1-right;
                if(l)t[6]=0.;
                if(r)t[7]=0.;''').replace('m[6+k]-=clip(m[6+k],-limit,limit);','''if(k?r:l)m[6+k]=0.;
                        else m[6+k]-=clip(m[6+k],-limit,limit);''').replace('if((t[6]==0&&left>.3)||(t[7]==0&&right>.3))lock+=5;', '''if(l||r){
                    assert((l&&t[6]==0.)||(r&&t[7]==0.));
                    lock+=5;
                }''')
    assert 'if(l)t[6]=0.' in s and 'if(k?r:l)' in s
    (p/'locked.hpp').write_text(s)
    for tag in ('speed','free','grid'):
        e=(p/('nom'+tag+'.cpp')).read_text().replace('nom'+tag+'_plant.hpp','locked.hpp')
        assert 'locked.hpp' in e
        (p/('locked'+tag+'.cpp')).write_text(e)
        subprocess.run([os.getenv('CXX','clang++'),'-std=c++17','-O3','-I.','build/locked'+tag+'.cpp','-o','build/locked'+tag],cwd=H,check=True)
def design(batch):
    for q in read('extra'):
        if batch=='lockfast' and q['mode'] not in ('proportional','unscaled','unscaledmodel','unscaledhold','discrete'):continue
        if batch=='lockgrid' and (q['mode'] not in ('proportional','unscaled','discrete') or q['seed']!=55163):continue
        if batch=='lockdelay' and (q['mode']!='unscaled' or q['seed']!=55163):continue
        a=dict(q,batch=batch,sim=q['sim'].replace('nom','locked'))
        if batch=='lockfast':a['speed']=2.
        if batch=='lockgrid':
            for i,g in enumerate([10,100,200]):yield dict(a,q=g,id=3*q['id']+i)
        elif batch=='lockdelay':
            for i,v in enumerate([.04,.48]):yield dict(a,lag=v,id=2*q['id']+i)
        else:yield a
        if batch=='locked' and a['mode']=='proportional':
            for m in ('twist','valvepd','pursuit','fixed'):yield dict(a,proxy=m,mode=m)
def runlocked(q):
    if q['mode'] in ('twist','valvepd','pursuit'):one(q)
    else:launch(q)
if __name__=='__main__':
    lockbuild()
    for batch in ('locked','lockgrid','lockdelay','lockfast'):
        data=list(design(batch))
        (H/(batch+'.json')).write_text(json.dumps(data,indent=1)+'\n')
        print(batch,len(data),flush=True)
        if os.getenv('PREPARE')!='1':
            with ThreadPoolExecutor(max_workers=6) as pool:list(pool.map(runlocked,data))
