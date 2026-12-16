from score import *
def probe():
    subprocess.run([os.getenv('CXX','clang++'),'-std=c++17','-O3','-Ibuild','probe.cpp','-o','build/probe'],cwd=H,check=True)
    subprocess.run([str(H/'build/probe')],cwd=H,check=True)
    x=pd.read_csv(H/'runs/probe.csv');rows=[]
    for (kind,z,age,level),d in x.groupby(['kind','z','age','level']):
        base=d[d.input==0]
        for u,y in d.groupby('input'):
            close(y.iloc[0,6:10].to_numpy(float),base.iloc[0,6:10].to_numpy(float))
            turn=y.yaw_deg.to_numpy()-base.yaw_deg.to_numpy()
            changes=abs(np.diff(turn))/.2
            rows.append(dict(kind=kind,z=z,age=age,level=level,input=u,initial_v=y.v.iloc[0],dv=(y.v.to_numpy()-base.v.to_numpy()).min(),
                delta_angle=turn[-1],yaw_peak=changes.max(),peak_interval_end_s=.2*(np.argmax(changes)+1) if u else np.nan,
                rear_final_deg=y.rear_deg.iloc[-1],rear_peak_deg=abs(y.rear_deg).max(),lock_ms=y.locked_ms.iloc[1:].sum()))
    r=save('probe',rows)
    print(r[(r.input==100)&(r.kind=='track')].round(3).to_string(index=False))
    print(r[(r.input==180)&(r.kind=='wheel')].groupby('level').rear_final_deg.agg(['min','max']))
if __name__=='__main__':probe()
