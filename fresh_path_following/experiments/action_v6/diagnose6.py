"""Post-hoc discrimination checks. Reference scores use no outcome for prediction."""
from data6 import *
def discrimination():
    z=tab('confirmation_action');z=z[z.branch<5].copy()
    d=z.all_cm-z.none_cm;z['amplitude']=abs(d);z['prior']=(2*z.weight-1)*d**2;z['helped']=z.benefit_cm>0
    z['picked']=z.transport>0;z['correct']=z.picked==z.helped
    cols=['history','stage','target']
    save('sign_diagnostics',z.groupby(cols+['helped']).agg(n=('tick','size'),mass=('mass','median'),amplitude=('amplitude','mean'),weight=('weight','mean'),predicted_positive=('picked','sum'),right=('correct','sum')).reset_index())
    rows=[];i,j=np.triu_indices(5,1)
    for key,t in z.groupby(cols):
        get=lambda s:t[s].to_numpy().reshape(-1,5)
        benefit=get('benefit_cm');gap=benefit[:,i]-benefit[:,j];opposite=benefit[:,i]*benefit[:,j]<0
        m=get('mass');support=.5*(m[:,i]+m[:,j])
        for name in ['amplitude','weight','prior','transport']:
            a=get(name);r=a[:,i]-a[:,j];score=.5+.5*np.sign(gap*r);score[abs(r)<1e-10]=.5
            for label,v in [('all',opposite),('below_one',opposite&(support<1)),('one_or_above',opposite&(support>=1))]:
                rows.append(dict(zip(cols,key),score=name,group=label,n=v.sum(),hits=score[v].sum(),rate=score[v].mean() if v.any() else np.nan,mass=np.median(support[v]) if v.any() else np.nan))
    save('amplitude_control',rows)
if __name__=='__main__':discrimination()
