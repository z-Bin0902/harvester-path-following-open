classdef Policy < feedback_v3.Policy
    % One bounded first command for two models. Each speed alternative gets
    % its own trajectory, drive memory, linearization and recovery cost.
    properties
        judge
        stage1=nan(1,64)
        lookup=nan(1,32)
        trackSpeed=nan(1,10)
        mem10=zeros(1024,6)
        hNow=zeros(1,6)
        latent=nan(1,35)
        extended=nan(1,208)
        evaluation=nan(1,15)
        caution=NaN
        support=nan(1,64)
        historyUR=zeros(0,2)
        lagged=0
        resources
        speedBias=0
        choices=nan(1,18)
        checks=nan(1,8)
    end
    methods
        function self=Policy(seed,mode)
            self@feedback_v3.Policy(seed,"joint");
            self.mode=string(mode);self.judge=joint11.Judge();
        end
        function [u,d]=step(self,nav,path,t)
            assert(isequal(sort(fieldnames(path)),{'samples';'spacing'}));
            validateattributes(nav,{'double'},{'size',[8 1],'finite','real'});
            assert(isfinite(t)&&(isinf(self.lastTime)||abs(t-self.lastTime-.2)<1e-7));
            started=tic;last=self.previous;n=round(t*5);J=self.judge;
            if self.mode=="freeze" && n>300
                self.rl.learning=false;J.learning=false;
            end
            a=self.rl.observe(nav,last);self.base.observe(nav,a,last,path);
            version=self.rl.modelVersion;self.deployed=self.rl.model;
            [ub,em0,bOK]=self.base.propose(a,self.limits);
            [ur,rOK]=self.rl.propose(t);
            if ~isempty(J.prev)
                p=J.prev;
                err=[self.mid-last;self.mid+last]-.5*(nav(7:8)+p(5)+[-p(3);p(3)]);
                rr=[.25 .25 .5 .5 .75 .75];
                self.hNow=rr.*self.hNow+(1-rr).*repmat(err',1,3);
                if J.learning
                    j=J.n+1;
                    if j+1>size(self.mem10,1), self.mem10(end+1024,6)=0; end
                    self.mem10(j+1,:)=self.hNow;
                end
            end
            J.observe([a.z;a.v;mean(nav(7:8))],last,self.mid);
            fit=feedback_v3.Policy.pair(self.base.trackFit,self.rl.model);
            x=[a.e;a.h;a.z;last;1];[w,em,er]=self.reliability(x,a);
            if n>0
                self.lagged=.55*self.lagged+.45*last;
                self.historyUR(end+1,:)=[self.lagged,a.z(1)];
                self.historyUR=self.historyUR(max(1,end-9):end,:);
            end
            [refs,self.resources]=capacity_v4.governor("servo",self.historyUR,a,nav,last,2);
            self.resources(6)=max(self.resources(6),1-(1-abs(self.lagged)/1.05)^2);
            if self.mode=="servo",refs=2;end
            self.speedTarget=2;self.extra=[version,2,NaN,NaN,NaN,NaN];
            ready=self.rl.transitions>20 && numel(self.rl.nextPlan)>=16 && rOK && bOK;
            old=self.alpha;u=ub;which=0;vals=nan(1,15);first=vals;
            self.choices=nan(1,18);
            if ready
                v=self.speedPreview();
                self.speedBias=self.resources(2)*self.resources(6);
                gap=self.mid-self.oldSpeed;dv=a.v-self.oldSpeed;
                if isfinite(self.previousGap) && self.rl.learning
                    dg=gap-self.previousGap;
                    self.gram=.989*self.gram+dg^2;self.rhs=.989*self.rhs+dg*(dv-self.oldDelta);
                end
                self.previousGap=gap;self.oldSpeed=a.v;self.oldDelta=dv;
                slope=max(0,min(1,self.rhs/self.gram));self.extra(3)=slope;
                plan=self.rl.nextPlan(1:16);
                [prior,exposure,near]=speed_v6.support("bothFree",plan,last,self.rl,self.memory);
                [prior,self.caution,self.evaluation]=slip71.evaluate(J,self.rl,self.memory,plan,last,...
                    a.v,self.mid,prior,exposure,near,"rateSlip");
                slow=feedback_v3.Policy.pair(self.base.trackFit,self.rl.bank);
                delta=fit-slow;[B,Vinv]=joint11.identify(self);
                minimum=Inf;
                for j=1:numel(refs)
                    ref=refs(j);
                    vs=capacity_v4.preview(a,v,ref,self.mid,self.integral,slope,self.speedBias);
                    [~,~,~,~,warm]=action_v6.geometry(x,slow,a,vs,w,ub,ur,old,"fork",delta,prior);
                    [lambda,sh,q,velocity,dbg]=joint11.predict(self,warm,B,Vinv,ref);
                    local=1./(1+max(0,sh.lev));sh.support=cumprod(local);
                    mix=sh.support;mix(1:5)=local(1:5);
                    vv=vs;vv(1:10)=max(.3,min(3.4,vs(1:10)+mix'.*(velocity(:)-vs(1:10))));
                    [cmd,id,~,log,preview,cost,margin,expected]=joint11.geometry(x,slow,a,vv,w,ub,ur,old,"fork",delta,lambda,sh);
                    if self.mode=="expected",margin=expected;end
                    progress=sum(.985.^(0:15))*25*(.05/.2)^2*(ref-2)^2;
                    loss=cost+progress+double(self.mode~="nomargin")*margin;
                    self.extra(j+3)=loss;
                    self.choices(6*(j-1)+(1:6))=[cmd,cost,margin,progress,loss,log(2)];
                    if j==1 || loss<minimum
                        minimum=loss;u=cmd;which=id;rec=log;self.speedTarget=ref;
                        self.stage1=[prior(:);plan(:);warm(:)]';
                        self.support=[lambda(:);plan(:);preview(:)]';
                        self.lookup=q;self.latent=dbg;self.trackSpeed=[vs(1:5)',vv(1:5)'];
                        self.extended(1:16)=vs;self.extended(17:32)=vv;
                        self.extended(33:48)=warm(:,2);self.extended(49:58)=sh.lev;
                        self.extended(65:134)=sh.dyn;self.extended(177:186)=velocity;
                        self.extended(193:208)=warm(:,1);
                    end
                end
                self.extra(2)=self.speedTarget;
                vals(1:numel(rec))=rec;first(which)=u;
            end
            self.checks=[J.n,norm(J.cross,'fro'),self.gram,self.rhs,self.rl.fits,J.signal,norm(self.hNow),self.speedBias];
            assert(isfinite(u)&&abs(u)<=1.05+1e-11&&abs(u-last)<=.105+1e-11);
            self.base.commitApplied(u,a);self.rl.commitApplied(u);
            entry=struct('x',x,'fit',fit,'version',version,'speed',a.v,'k',a.k(1),'applied',u);
            self.memory=[self.memory,entry];self.memory=self.memory(max(1,end-9):end);
            self.previous=u;self.lastTime=t;
            self.audit=[w,em,er,old,which,NaN,NaN,which>9,vals,first,nan(1,19)];
            d=struct('uBase',ub,'uRL',ur,'alpha',NaN,'rlValid',rOK,'mheValid',bOK,...
                'epsM',em0,'epsR',self.rl.epsR,'sigma',self.rl.sigma,'ey',a.e,'heading',a.h,...
                'lead',max(abs(a.k(1:11))),'exc',NaN,'advantage',NaN,'phase',NaN,'surprise',NaN,'n',self.rl.transitions,...
                'modelVersion',version,'valueVersion',self.rl.valueVersion,'td',self.rl.ledger(3),...
                'value',self.rl.ledger(2),'reward',self.rl.ledger(1),'baseMs',self.base.solveMs,...
                'fallback',self.base.fallback,'totalMs',1000*toc(started));
        end
    end
end
