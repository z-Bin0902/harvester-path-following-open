from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from data8 import *
def build():
    a=(H/'+lookup_v8/Policy.m').read_text().replace('lookup_v8.update','paired8.update')
    put('contrast/+paired8/Policy.m',a)
    a=(H/'+lookup_v8/update.m').read_text().replace('if mode=="local" || mode=="partial"','if mode=="local" || mode=="partial" || mode=="pure"').replace('gain=1/(1+h(k));','gain=1/(1+h(k));if mode=="pure",gain=1;end')
    put('contrast/+paired8/update.m',a)
    b=(U/'balance/branch.inc').read_text()
    b=b[:b.index('labels=')]+'''labels=["rateSlip","query","refine","both","local","pure","localFixed"];
'''+b[b.index('N=110;'):]
    b=b.replace('original=1+double(mode=="rate");','original=1;assert(mode=="rateSlip")').replace('b=uncertainty_v7.Model();','b=slip71.Model();')
    b=b[:b.index('st.policy.treatment=')]+'''st.policy.variant8=labels(l);forced=[];
        if l==7
            forced=mean(Z(:,43:44,1,e),2);
            st.policy.variant8="local";
        end
        '''+b[b.index('assert(isequal(st.x,'):]
    a=(H/'trial8.m').read_text().replace('function result=trial8(job,folder)','function branch8(job,folder,source)').replace('lookup_v8.Policy','paired8.Policy')
    a=a[:a.index('trace=nan(n,')]+b+a[a.index('    function [st,z,fieldRow]=advance'):]
    a=once(a,'st.mid=mid;',"""if ~isempty(forced),mid=forced(j-start+1);end
        st.mid=mid;""")
    put('contrast/branch8.m',a)
    a=(H/'batch8.m').read_text().replace('function batch8','function replay8').replace(',here);',",here,fullfile(here,'contrast'));")
    a=a[:a.index('if worker==1')]+"""q=q(strcmp({q.mode},'rateSlip'));
for j=worker:count:numel(q)
    t=q(j);folder=fullfile(here,'runs','matched',t.scene,num2str(t.seed),t.mode);
    if isfile(fullfile(folder,'branches.mat')),continue;end
    source=fullfile(here,'runs',manifest,t.scene,num2str(t.seed),t.mode,'trajectory.mat');
    fprintf('Replay %d %s %d %s\\n',j,t.scene,t.seed,t.mode);
    limit=tic;
    while ~isfile(fullfile(fileparts(source),'outcome.json'))
        assert(toc(limit)<420,'Source run not available');pause(2);
    end
    branch8(t,folder,source);
end
end
"""
    put('contrast/replay8.m',a)
if __name__=='__main__':build()
