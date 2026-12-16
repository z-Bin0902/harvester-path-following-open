from run import *
# Resample two continuous shapes and both mirrors on the same 4 cm grid.
# The first full turn begins at 5.6 m, or at 42 m in the delayed-excitation ablation.
def shape(route,mirror,space,start):
    src=V/'paths'/('test_'+str(route)+'_0')
    raw=np.loadtxt(src.with_suffix('.txt'));g=np.loadtxt(src.with_suffix('.gates'))
    grid=np.arange(0,start+(raw[-1,0]-g[0,0])*space,.04)
    s=(grid-start)/space+g[0,0]
    x=np.interp(s,raw[:,0],raw[:,1])*space
    x-=x[0]
    if s[0]<0:x+=space*(np.minimum(s,0.)-s[0])
    sign=1-2*mirror
    y=sign*space*np.interp(s,raw[:,0],raw[:,2])
    h=sign*np.interp(s,raw[:,0],raw[:,3])
    k=sign*np.interp(s,raw[:,0],raw[:,4])/space
    g=(g-g[0,0])*space+start
    name='r%d_%d_%d_%d'%(route,mirror,round(space*100),round(start*100))
    file=H/'paths'/name
    np.savetxt(file.with_suffix('.txt'),np.c_[grid,x,y,h,k],fmt='%.12g')
    np.savetxt(file.with_suffix('.gates'),g,fmt='%.12g')
    return name,g[2,0]+1.6
def make(batch):
    modes=['online','response','fixed','stop4','stop12','stop60','early']
    if batch=='hold':modes=['online','fixed']
    if batch=='straight':modes=['online','stop4']
    if batch=='fast':modes=['online','fixed','stop60']
    i=0
    for a,r in enumerate([25000387,25300534]):
        for side in (0,1):
            path,event=shape(r,side,1. if batch=='tight' else 1.5,42 if batch=='straight' else 5.6)
            for j,seed in enumerate([70283,70519,70901]):
                for soft in [0,1]:
                    if batch in ['fast','straight','hold'] and soft!=(a+side+j)%2:continue
                    for kind in [0,1,2]:
                        for m in modes:
                            yield case(batch,i,m,kind,path,event,[-.83,.09,.87][(j+a+side)%3],seed,[.10,.26,.42][(j+2*a+side)%3],2. if batch=='fast' else 1.2,1.4*a+1.8*j,soft,int(batch=='hold'))
                        i+=1
if __name__=='__main__':
    for b in ('wide','tight','hold','straight','fast'):
        save_manifest(b,make(b))
        print(b,len(read(b)))
