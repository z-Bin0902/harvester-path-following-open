from data7 import *
def quick(group):
    rows=[]
    for q in jobs(group):
        f=raw(q)
        if not f.with_name('outcome.json').exists():continue
        d=load(f);t=d['trace'];e=t[:,2]*100;g=d['gates'];p=q['pattern'];i=switches(q,d)[0];u=event(key(q),t,0,i);out=parts(t,g[4 if p=='BAB' else 2])[2]
        z=dict(key(q),whole=rms(e),peak=peak(e),first=u['e6_cm'],band=u['band6'],out=out,time=t[-1,0],maxms=t[22:,61].max(),avgms=t[22:,61].mean())
        if p in ('ABA','BAB'):
            p0=probe(q['route'],p[1],V6/'runs/speed_exam') if group in ['dev','tune'] else None
            if p0:
                a=exam(p0,d['paramsLog'][i+100:i+101,:18].reshape(1,3,6).transpose(0,2,1))
                z['at20']=a[0,0]
        rows.append(z)
    x=pd.DataFrame(rows);print(len(x));print(x.groupby(['pattern','mode']).agg(n=('route','size'),**{k:(k,'mean') for k in ['whole','peak','first','band','out','time','avgms','at20'] if k in x}).round(2).to_string())
if __name__=='__main__':quick(sys.argv[1])
