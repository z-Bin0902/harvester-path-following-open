from score import *
if __name__=='__main__':
    subprocess.run([os.getenv('CXX','clang++'),'-std=c++17','-O3','-Ibuild','isolate.cpp','-o','build/isolate'],check=True,cwd=H)
    rows=[]
    for b in ['wide','tight','fresh']:
        for q in read(b):
            if q['kind']!=2 or q['mode']!='online':continue
            p=raw(q);dest=p.with_suffix('.isolate.csv')
            subprocess.run([str(H/'build/isolate'),str(p),str(dest)]+[str(q[k]) for k in ['z','lag','phase','ref']],check=True)
            a=pd.read_csv(dest)
            source=p if b=='fresh' else raw(dict(q,batch='review' if b=='wide' else 'review_tight'))
            ref=pd.read_csv(source.with_suffix('.fork.csv'))
            close(a[['ticks','turn','change_v']],ref[['ticks','turn','change_v']])
            close(a.nominal_deg,ref.heading_deg,.0001)
            close(a.both_deg,ref.alternative_deg,.0001)
            a['batch']=b;a['id']=q['id'];a['raw']=str(dest.relative_to(H));a['sha256']=digest(dest)
            for m in ['speed_only','switch_only','both']:a[m+'_abs']=abs(a[m+'_deg']-a.nominal_deg)
            a['same_turns']=(a.nominal_turns==a.switch_turns)*1
            rows.append(a)
    d=save('isolate',pd.concat(rows))
    print(d.groupby(['batch','ticks'])[['speed_only_abs','switch_only_abs','both_abs','same_turns']].mean().round(2))
    print(d.groupby('batch')[['speed_only_abs','switch_only_abs','both_abs','same_turns']].mean().round(2))
