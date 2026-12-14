from data9 import *
def compact(k):
    out=[]
    for q in jobs(k):
        file=path(q)
        if not file.with_name('outcome.json').exists():continue
        d=load(file);t=d['trace'];e=t[:,2]*100;s=t[:,1];p=q['pattern'];b=switches(q,d)[0]
        assert d['result']['complete']
        row=dict(key(q),side='R' if q['mirror'] else 'L',target=p[1],whole=rms(e),early=rms(e[b:b+31]),rms620=rms(e[b+30:b+101]),stable=int(peak(e[b+30:b+101])<=5),time=t[-1,0],ms=t[:,61].mean())
        if len(p)>3:
            a=18+2*(p[0]=='B')
            for j,l in enumerate(['first','second']):
                g=d['gates'][a+j];row[l]=rms(e[(s>=g[2])&(s<g[3])])
        out.append(row)
    z=pd.DataFrame(out);print(len(z))
    if len(z):
        print(z.groupby('mode')[list(row)[7:]].mean().round(3).to_string())
        print(z.groupby(['side','target','mode'])[['rms620','stable']].mean().unstack().round(3).to_string())
if __name__=='__main__':
    for k in sys.argv[1:] or ['dev']:compact(k)
