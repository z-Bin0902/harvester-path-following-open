from design import *
SERVO=['gservo','gservo2','gused','gnominal']
if __name__=='__main__':
    manifest('servo',[job("dev",r,s,m) for r,ss in OLD.items() for s in ss for m in SERVO])
