from build7 import *
def tune():
    f=H/'+uncertainty_v7/evaluate.m'
    a=f.read_text();code=(H/'experience.inc').read_text()
    if code not in a:f.write_text(once(a,'elseif endsWith(mode,"Watch")',code+'elseif endsWith(mode,"Watch")'))
    schedule('tune',[4001737,4179529,4337581,4497157],[813137],dict.fromkeys(['ABA','BAB','AAA','ACA','mix'],['rateMass','rateSpread','rateUnion','rateCount','rateCountMix']))
if __name__=='__main__':tune()
