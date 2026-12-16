"""Materialize experimental adapters without changing the baseline imports."""
from gen import A, E, B, sub
t=(E/'uncertainty_v7/slip/+slip71/Model.m').read_text().replace('classdef Model','classdef Judge')
t=t.replace('        prev=[]','        learning=true\n        prev=[]').replace('dy=z-self.prev;self.n=self.n+1;', 'dy=z-self.prev;')
t=t.replace('                x=slip71','                if self.learning\n                self.n=self.n+1;\n                x=slip71').replace('                if self.n>=20','                end\n                if self.n>=20')
(A/'Judge.m').write_text(t)
t=(B/'+horizon10/update.m').read_text()
fit=t[t.index('T=J.data'):t.index('A=rl.bank;')]
fit=sub(fit,'if any(tag','    reg=', '''if ctrl.mode=="nomemory"
    W=zeros(6,0);
else
''')
fit=fit.replace('rho=[.25;.25;.5;.5;.75;.75];ng=6;','')
(A/'identify.m').write_text('''function [B,Vinv]=identify(ctrl)
% Each candidate has access to the identical causal information set.
J=ctrl.judge;n=J.n;
'''+fit+'end\n')
t=sub(t,'tag=','J=ctrl','N=10;runN=N;ng=6;rho=[.25;.25;.5;.5;.75;.75];\n')
t=sub(t,'T=J.data','A=rl.bank;', '')
t=t.replace('=update(ctrl,best)','=predict(ctrl,best,B,Vinv,ref)').replace('mem(end,:)','ctrl.hNow').replace('ctrl.speedTarget','ref').replace('if ~any(tag==["coupled","coupledTwice"]), DN(4:5,:)=0;end','DN(4:5,:)=0; % hold longitudinal preview fixed within this one QP')
t=sub(t,'    if ~any(tag==["static"','    D=DN;', '''    meanerr=M(k)-.5*(z(5)+nxt(5));turnerr=u-.5*(z(3)+nxt(3));
    dm=-.5*(D(5,:)+DN(5,:));dt=E(k,:)-.5*(D(3,:)+DN(3,:));
    h=rho.*h+(1-rho).*repmat([meanerr-turnerr;meanerr+turnerr],ng/2,1);
    Dg=rho.*Dg+(1-rho).*repmat([dm-dt;dm+dt],ng/2,1);
''')
(A/'predict.m').write_text(t)
t=(B/'recovery/+recover10/geometry.m').read_text()
t=t.replace('preview,loss]','preview,loss,margin]').replace('loss=Inf;', 'loss=Inf;margin=0;')
t=sub(t,'    stress=','    best=counter', '''    % Only the part still unreachable AFTER the skipped increment.
    % Cancel the skipped diagonal, retain the actuator cone on the suffix.
    % Quadratic sensitivity in the same units as the nominal loss.
    spill=tril(a1-z(1:n),-1);
    if numel(z)==2*n-1
        second=tril(a2-z(ix),-1);
        spill=[spill;second(2:end,:)];
    end
    margin=max(0,max(sum(spill.*(H*spill),1)));
''')
(A/'geometry.m').write_text(t)
