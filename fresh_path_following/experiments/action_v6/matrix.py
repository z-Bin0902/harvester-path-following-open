"""Factory for the held-out schedule. Hash this before generating any routes."""
from schedule import schedule
from build6 import *
A='adaptive'
SPEED='adaptive_reserve'
GATE='both'
FREE='allFree_reserve'
NEW='bothFree_reserve'
SHORT='coverFree_reserve'
LONG='noneFree_reserve'
NO_VALUE=NEW+'_nv'
arms=[A,GATE,SPEED,'both_reserve',FREE,SHORT,LONG,NEW]
R=[2173201,2267513,2390557,2526151,2647729,2783167]
S=[521021,551903,583127]
LR=[2931037,3075581,3181127,3297839];LS=[613117,637069,651091]
if __name__=='__main__':
    core=[A,'anchor','context','step',GATE,SPEED,FREE,SHORT,LONG,NEW,NO_VALUE]
    stress=[A,FREE,NEW]
    schedule('longrun',LR,LS,dict.fromkeys(('ABABABABABA','BABABABABAB'),[A,FREE,NEW]))
    schedule('test',R,S,dict(ABA=core,BAB=core,AAA=stress,ACA=stress,mix=stress+['step','fixed','mhe','freeze','v4']))
    schedule('recheck',[244997],[51193,73589,95383],dict(mix=[A,SPEED,FREE,NEW,'v4','anchor']))
