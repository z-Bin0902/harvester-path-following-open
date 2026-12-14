from pathlib import Path
import os,json
H=Path(__file__).resolve().parent;P=Path(os.getenv('P', H.parents[1]));B=P/'experiments/lookup_v8'
def prepare():
    qs=[]
    for k in ['confirm','reversed','review']:
        for q in json.loads((B/(k+'.json')).read_text()):
            if q['mode']=='sync' and len(q['pattern'])==11:
                qs.append(dict(q,origin=q.get('origin',k)))
    assert len(set((q['scene'],q['seed']) for q in qs))==len(qs)==96
    f=H/'prefix.json';s=json.dumps(qs,indent=1)+'\n'
    if f.exists():assert f.read_text()==s
    else:f.write_text(s)
if __name__=='__main__':prepare()
