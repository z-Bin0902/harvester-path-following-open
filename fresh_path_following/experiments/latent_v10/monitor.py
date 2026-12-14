from data10 import *
def check(k):
    arr=[];prev=set()
    for q in jobs(k):
        v=[(q,H)]
        if 'archive' in q and (q['scene'],q['seed']) not in prev:
            prev.add((q['scene'],q['seed']))
            v.extend((dict(q,cohort=q['archive'],mode=m),Q) for m in ['sync','direct'])
        for r,root in v:
            f=path(r,root)
            if not f.with_name('outcome.json').is_file():continue
            d=load(f);t=d['trace'];e=t[:,2]*100;s=t[:,1];p=q['pattern']
            a=switches(r,d)[0];g=d['gates'];z=e[a+30:a+101]
            row=dict(mode=r['mode'],route=q['route'],seed=q['seed'],side='R' if q['mirror'] else 'L',ground=p[1],whole=rms(e),e6=rms(e[a:a+31]),rms620=rms(z),peak620=peak(z),stable=int(peak(z)<=5),ms=t[:,61].mean())
            if len(p)>3:
                idx=18+2*(p[0]=='B')
                for j,l in enumerate(['first','second']):
                    y=g[idx+j];row[l]=rms(e[(s>=y[2])&(s<y[3])])
            arr.append(row)
    x=pd.DataFrame(arr)
    print(len(x))
    if len(x):
        print(x.groupby(['side','ground','mode']).agg({**{i:'mean' for i in x.columns[5:]},'route':'size'}).round(3).to_string())
        if 'first' in x:
            print(x.dropna().pivot(index=['side','route'],columns='mode',values=['first','second']).round(3).to_string())
if __name__=='__main__':check(sys.argv[1] if len(sys.argv)>1 else 'dev')
