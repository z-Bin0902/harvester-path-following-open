from design import *
GEO=['gmirror','gcoord','gfree','gact','gcap','gconstant']
if __name__=='__main__':
    manifest('geometry',[job("dev",r,s,m) for r,ss in OLD.items() for s in ss for m in GEO])
