from data9 import *
s=(H/'+history9/Policy.m').read_text()
s=s[:s.index('                    if any(self.variant9==["sync"')]+(H/'contrast/split.inc').read_text()+s[s.index('                    h=self.lookup'):]
s=s.replace('double(self.variant9=="repeat")','double(any(self.variant9==["repeat","directRepeat"]))')
put('contrast/+split9/Policy.m',s)
s=(H/'contrast/exitbatch9.m').read_text().replace('exitbatch9','splitbatch9').replace('exit9(t','split9run(t').replace('exits','split')
put('contrast/splitbatch9.m',s)
s=(H/'contrast/exit9.m').read_text().replace('exit9(','split9run(').replace('history9.Policy','split9.Policy')
s=s.replace('N=90;','starts=[find(T(:,2)>=cuts(1),1);starts(:)];N=101;')
s=s[:s.index('labels=[')]+'''labels=["sync","direct","repeat","directRepeat","speedOnly","oldSpeed","nominal","sensitivity"];'''+s[s.index('K=numel(labels);'):]
s=s.replace('K,2)','K,3)').replace('zeros(10,2)','zeros(10,3)').replace('for e=1:2','for e=1:3')
s=s[:s.index('        if l==5,forced=')]+s[s.index('        assert(isequal(st.x,'):]
s=s.replace('for jj=1:N','for jj=1:(90+11*(e==1))').replace('exits.mat','split.mat')
put('contrast/split9run.m',s)
