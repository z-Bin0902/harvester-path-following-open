from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from build7 import *
B=H/'slip'
SHORT=[6180217,6299153,6451117,6583351];LONG=[6737713,6871151,6982733,7115159]
SS=[1101181,1120391,1148573];LS=[1180109,1213981,1239871]
def create():
    arms=['joint','rate','rateSlip']
    schedule('extra',SHORT,SS,dict.fromkeys(['ABA','BAB','AAA','ACA','mix','AHA','BSB'],arms))
    schedule('repeat',LONG,LS,dict.fromkeys(['ABABABABABA','BABABABABAB'],arms))
    for f in ['Model.m','features.m','evaluate.m','Policy.m']:
        s=(H/'+uncertainty_v7'/f).read_text().replace('uncertainty_v7.','slip71.')
        if f=='features.m':s=once(s,'abs(d)*b;','').replace('d=z(3);','')
        if f=='Model.m':
            for x,y in [('19,5','14,5'),('(19)','(14)'),(',25',',20'),('19,24','14,19'),('1:19','1:14'),('20:24','15:19'),('1:24','1:19'),('1,13','1,8')]:
                s=s.replace(x,y)
        if f=='evaluate.m':s=s.replace('19 measured','14 measured')
        put('slip/+slip71/'+f,s)
    s=(H/'trial7.m').read_text().replace('function result=trial7','function result=trial71').replace('zone(pattern(kk))','zone71(pattern(kk))')
    s=once(s,'state.policy=uncertainty_v7.Policy(job.seed,variant);','''if mode=="rateSlip"
            state.policy=slip71.Policy(job.seed,variant);
        else
            state.policy=uncertainty_v7.Policy(job.seed,variant);
        end''')
    put('slip/trial71.m',s)
    s=(M/'zone.m').read_text().replace('field=zone(','field=zone71(')
    s=once(s,"    otherwise,error","    case 'H',field=zone('A');field(7)=2100;\n    case 'S',field=zone('B');field(7)=200;\n    otherwise,error")
    put('slip/zone71.m',s)
    put('slip/probes71.m',(H/'probes7.m').read_text().replace('probes7(','probes71(').replace("'longrun'","'repeat'"))
    put('slip/exam71.m',(V6/'action_exam.m').read_text().replace('function action_exam','function exam71').replace("'test.json'","'extra.json'").replace("'longrun.json'","'repeat.json'"))
    s=(H/'batch7.m').read_text().replace('batch7(','batch71(').replace("act,'speed'),here","act,'speed'),here,fullfile(here,'slip')").replace("'longrun'","'repeat'").replace('action_exam(','exam71(').replace('probes7(','probes71(').replace('trial7(','trial71(')
    s=s[:s.index("    if strcmp(manifest,'fork')")]+s[s.index('        if ~done,trial'):].replace('        if','    if').replace('    end\n    fprintf','    fprintf')
    put('slip/batch71.m',s)
def verify(create=False):
    files=[*B.rglob('*.m'),B/'protocol.md',B/'lock71.py',H/'registered.json',H/'extra.json',H/'repeat.json',H/'balance/compare.py']
    a={str(f.relative_to(H)):sha(f) for f in sorted(files)}
    if create:
        assert not any((H/'runs'/g).exists() for g in ('extra','repeat'))
        with (B/'registered.json').open('x') as f:json.dump(a,f,indent=2)
    assert a==read(B/'registered.json')
    print('PASS V7.1 separate routes and simplified model')
if __name__=='__main__':create();verify('--create' in sys.argv)
