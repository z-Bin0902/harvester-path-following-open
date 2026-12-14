from data8 import *
def study(groups):
    rows=[]
    for k in groups:
        for q in jobs(k):
            if not raw(q).with_name('outcome.json').exists():continue
            d=load(raw(q));t=d['trace'];s=t[:,1];p=q['pattern'];e=t[:,2]*100;g=d['gates'];i=switches(q,d)[0];h=18+2*(p[0]=='B') if len(p)>3 else 2+2*(p=='BAB')
            ev=event(key(q),t,0,i);a=parts(t,g[h]);b=parts(t,g[h+1])
            rows.append(dict(k=k,mode=q['mode'],p='long' if len(p)>3 else p,route=q['route'],total=rms(e),max=peak(e),e6=ev['e6_cm'],band=ev['band6'],arc=a[1],first=a[2],second=b[2],p99=np.percentile(t[:,61],99),time=t[-1,0]))
    z=pd.DataFrame(rows);print(len(z));print(z.groupby(['p','mode']).agg(n=('total','size'),**{c:(c,'mean') for c in z.columns[4:]}).round(3).to_string())
if __name__=='__main__':study(sys.argv[1:])
