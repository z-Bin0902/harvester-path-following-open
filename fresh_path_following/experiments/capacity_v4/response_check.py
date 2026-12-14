"""Test the deployed local gain on the next observed yaw. Prediction uses no future reading."""
from common import *
from scipy.signal import lfilter
def run():
    c=tab('records');rows=[]
    for row in c[c['mode']=='gservo'].itertuples():
        d=load(H/row.mat);t=d['trace'];aux=d['resources'];x=t[:-1];gates=d['gates']
        lagged=lfilter([.45],[1,-.55],x[:,15])
        y=t[1:,47];trial=aux[:-1,0]*lagged;fixed=.85*lagged
        arc=np.any((x[:,1,None]>=gates[:,1]) & (x[:,1,None]<gates[:,2]),axis=1)
        for label,subset in [('all',np.ones(len(y),bool)),('arc',arc),('near_limit',abs(x[:,15])>=.9*1.05)]:
            if not subset.any():continue
            def err(z):return rms((y-z)[subset])
            rows.append(dict(cohort=row.cohort,route=row.route,seed=row.seed,segment=label,n=sum(subset),
                  adaptive_rad_s=err(trial),prior_rad_s=err(fixed),persist_rad_s=err(x[:,47]),more_than_bound=int(sum((abs(y)>aux[:-1,3])&subset)),
                  mean_credit=(aux[:-1,1]*aux[:-1,5])[subset].mean()))
    a=save('yaw_check',rows)
    print(save('yaw_groups',a.groupby(['cohort','segment']).agg(runs=('route','size'),ticks=('n','sum'),
       adaptive=('adaptive_rad_s','mean'),fixed=('prior_rad_s','mean'),persistence=('persist_rad_s','mean'),
       above=('more_than_bound','sum'),credit=('mean_credit','mean')).reset_index()).round(5).to_string(index=False))
if __name__=='__main__':run()
