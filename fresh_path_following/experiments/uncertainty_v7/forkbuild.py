from data7 import *
def build_fork():
    s=(V6/'speed/+speed_v6/Policy.m').read_text()
    s=once(s,'preference="base"','override=NaN\n        forceGate=NaN\n        preference="base"')
    s=once(s,'self.refNom=2-.4*self.caution;', '''if isfinite(self.override),self.caution=self.override;end
                    if isfinite(self.forceGate),lambda(:)=self.forceGate;end
                    self.refNom=2-.4*self.caution;''')
    s=s.replace('classdef Policy <','classdef Fork <').replace('function self=Policy(','function self=Fork(')
    put('+uncertainty_v7/Fork.m',s)
    s=(V6/'speed/speed_trial.m').read_text()
    s=once(s,'function result=speed_trial(job,folder)','function fork7(job,folder,source)')
    s=s.replace('speed_v6.Policy','uncertainty_v7.Fork')
    s=s[:s.index('trace=nan(n,')]+(H/'fork.inc').read_text()+s[s.index('    function [st,z,fieldRow]=advance'):]
    s=once(s,'st.mid=mid;',"""if ~isempty(forced),mid=forced(j-start+1);end
        st.mid=mid;""")
    put('fork7.m',s)
    src=read(V6/'speed/speedtest.json')
    logjobs('fork',[dict(j,cohort='fork') for j in src if j['mode']=='joint' and j['pattern'] in ('ABA','BAB')])
if __name__=='__main__':build_fork()
