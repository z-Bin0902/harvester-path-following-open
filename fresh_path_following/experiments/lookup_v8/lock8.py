from build8 import *
LONG=[7337717,7461133,7599821,7720391];LS=[1257803,1302539,1324777]
SHORT=[7847203,7961213,8099501,8227519];SS=[1394191,1409701,1430713]
ALL=['joint','rate','rateSlip','query','refine','both','local']
CORE=['joint','rateSlip','local']
def prepare():
    schedule('long',LONG,LS,['ABABABABABA','BABABABABAB'],ALL)
    schedule('mirror',LONG,LS,['ABABABABABA','BABABABABAB'],CORE,True)
    schedule('test',SHORT,SS,['ABA','BAB'],ALL)
    schedule('stress',SHORT,SS,['AAA','ACA','AHA','BSB','mix'],CORE)
def verify(create=False):
    fs=[*H.glob('*.m'),*(H/'+lookup_v8').glob('*.m'),*(H/p for p in ['data8.py','build8.py','second.inc','lock8.py','protocol.md','dev.json','cycles.json','long.json','mirror.json','test.json','stress.json'])]
    m={str(f.relative_to(H)):sha(f) for f in sorted(fs)}
    for root,names in [(U,['results_sha256.json','+uncertainty_v7/Model.m','+uncertainty_v7/evaluate.m','slip/zone71.m','slip/+slip71/Model.m','slip/+slip71/evaluate.m','slip/+slip71/features.m']), (V6,['results_sha256.json','+action_v6/geometry.m','speed/+speed_v6/support.m']),(M,['results_sha256.json','+memory_v5/Learner.m','retention.py','extended/cycles.m'])]:
        for n in names:m['../'+root.name+'/'+n]=sha(root/n)
    if create:
        assert not any((H/'runs'/n).exists() for n in ['long','mirror','test','stress'])
        with (H/'registered.json').open('x') as f:json.dump(m,f,indent=2)
    assert read(H/'registered.json')==m
    print('PASS V8 manifest, decisions and design')
if __name__=='__main__':prepare();verify('--create' in sys.argv)
