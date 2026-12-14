from data8 import *
def review():
    qs=[]
    for k in ['mirror','long','test','stress']:
        for t in jobs(k):
            if t['mode']=='local':qs.append(dict(t,mode='sync',cohort='review',origin=k))
    assert len({(q['scene'],q['seed']) for q in qs})==len(qs)==132
    logjobs('review',qs)
    fs=['speed/registered.json','review_plan.md','review_plan.py','review.json']
    put('review_sha256.json',json.dumps({n:sha(H/n) for n in fs},indent=2))
if __name__=='__main__':review()
