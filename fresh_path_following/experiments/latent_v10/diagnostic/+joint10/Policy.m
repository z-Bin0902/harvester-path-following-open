classdef Policy < feedback_v3.Policy
    % Shared first move. Infer local yaw capacity and account for track slip.
    properties
        intervention="trust"
        switches=0
        preference="base"
        treatment="joint"
        judge
        stage1=nan(1,64)
        lookup=nan(1,32)
        trackSpeed=nan(1,10)
        variant8="sync"
        variant9="sync"
        mem10=zeros(1024,6)
        latent=nan(1,35)
        extended=nan(1,208)
        evaluation=nan(1,15)
        caution=NaN
        method="adaptive"
        support=nan(1,64)
        historyUR=zeros(0,2)
        lagged=0
        resources
        refNom=2
        speedBias=0
        stopResponse=Inf
        stopValue=Inf
        frozen=[]
    end
    methods
        function self=Policy(seed,mode)
            self@feedback_v3.Policy(seed,"joint");
            self.mode=string(mode);self.judge=slip71.Model();
        end
        function [u,d]=step(self,nav,path,t)
            assert(isequal(sort(fieldnames(path)),{'samples';'spacing'}));
            validateattributes(nav,{'double'},{'size',[8 1],'finite','real'});
            assert(isfinite(t)&&(isinf(self.lastTime)||abs(t-self.lastTime-.2)<1e-7));
            started=tic;last=self.previous;
            if isempty(self.rl),self.rl=adaptive_shared.ShadowValueRL(self.chassis,self.seed,path);end
            n=round(t*5);
            if n>self.stopValue,self.rl.learnValue=false;end
            a=self.rl.observe(nav,last);self.base.observe(nav,a,last,path);
            if n==self.stopResponse,self.frozen=self.rl.model;end
            if n>self.stopResponse
                self.rl.model=self.frozen;self.rl.modelVersion=floor(self.stopResponse/10);
            end
            version=self.rl.modelVersion;self.deployed=self.rl.model;
            [ub,em0,bOK]=self.base.propose(a,self.limits);
            [ur,rOK]=self.rl.propose(t);
if ~isempty(self.judge.prev)
                % The previous command is the one actually applied. Integrate its
                % tracking error using only the belt measurements now available.
                first=self.judge.prev;
                err=[self.mid-last;self.mid+last]-.5*(nav(7:8)+first(5)+[-first(3);first(3)]);
                j=self.judge.n+1;
                if j+1>size(self.mem10,1), self.mem10(end+1024,6)=0; end
                rr=[.25 .25 .5 .5 .75 .75];
                self.mem10(j+1,:)=rr.*self.mem10(j,:)+(1-rr).*repmat(err',1,3);
            end
            self.judge.observe([a.z;a.v;mean(nav(7:8))],last,self.mid);
            fit=feedback_v3.Policy.pair(self.base.trackFit,self.rl.model);
            x=[a.e;a.h;a.z;last;1];
            [w,em,er]=self.reliability(x,a);
            if n>0
                self.lagged=.55*self.lagged+.45*last;
                self.historyUR(end+1,:)=[self.lagged,a.z(1)];
                self.historyUR=self.historyUR(max(1,end-9):end,:);
            end
            useGeo=startsWith(self.mode,"g");arm=self.mode;
            if useGeo,arm=extractAfter(arm,1);end
            [refs,self.resources]=capacity_v4.governor(arm,self.historyUR,a,nav,last,self.refNom);
            tokens=split(self.method,"_");label=tokens(1);
            if numel(tokens)>1
                switch tokens(2)
                    case "belt"
                        rho=1;
                    case "duty"
                        rho=max(self.resources(6),(last/1.05)^2);
                    case "reserve"
                        rho=max(self.resources(6),1-(1-abs(self.lagged)/1.05)^2);
                    case "smooth"
                        rho=max(self.resources(6),abs(self.lagged)/1.05);
                    case "servo"
                        rho=self.resources(6);
                    otherwise
                        error("Unknown common drive")
                end
                self.resources(6)=rho;
                if numel(tokens)>2 && tokens(3)=="one",refs=2;end
            end
            self.speedTarget=2;self.extra=[version,2,NaN,NaN,NaN,NaN];
            ready=self.rl.transitions>20 && numel(self.rl.nextPlan)>=13 && rOK && bOK;
            old=self.alpha;u=ub;which=0;actual=0;target=0;vals=nan(1,15);first=vals;
            if ready
                v=self.speedPreview();
                useServo=ismember(arm,["servo","servo2","nominal","used"]);
                if useServo,self.speedBias=self.resources(2)*self.resources(6);end
                gap=self.mid-self.oldSpeed;dv=a.v-self.oldSpeed;
                if isfinite(self.previousGap)
                    dg=gap-self.previousGap;
                    self.gram=.989*self.gram+dg^2;self.rhs=.989*self.rhs+dg*(dv-self.oldDelta);
                end
                self.previousGap=gap;self.oldSpeed=a.v;self.oldDelta=dv;
                slope=max(0,min(1,self.rhs/self.gram));self.extra(3)=slope;
                minimum=Inf;controller="hull";
                plan=self.rl.nextPlan(1:16);
                basic=ismember(label,["adaptive","anchor","context","v4","freeze","step"]);
                if ~basic
                    [lambda,exposure,near]=speed_v6.support(label,plan,last,self.rl,self.memory);
                    if any(self.variant8==["joint","rate"])
                        [lambda,self.caution,self.evaluation]=uncertainty_v7.evaluate(self.judge,self.rl,...
                            self.memory,plan,last,a.v,self.mid,lambda,exposure,near,self.treatment);
                    else
                        [lambda,self.caution,self.evaluation]=slip71.evaluate(self.judge,self.rl,...
                            self.memory,plan,last,a.v,self.mid,lambda,exposure,near,self.treatment);
                    end
                    self.refNom=2-.4*self.caution;
                    if endsWith(label,"Free"),controller="fork";end
                    slow=feedback_v3.Policy.pair(self.base.trackFit,self.rl.bank);
                    delta=fit-slow;
                else
                    lambda=ones(16,1);
                end
                if self.variant9=="cruise",refs(:)=2;end
                if self.intervention=="slow",refs(:)=1.8;end
                for j=1:numel(refs)
                    ref=refs(j);
                    if useServo
                        [vs,ks]=capacity_v4.preview(a,v,ref,self.mid,self.integral,slope,self.speedBias);
                    else
                        [vs,ks]=feedback_v3.velocity(a,v,ref,self.mid,self.integral,slope);
                    end
                    if useGeo
                        if basic
                            [candidate,id,frac,log,preview,loss]=capacity_v4.geometry(x,fit,a,vs,w,ub,ur,old,controller);
                        else
                            [candidate,id,frac,log,preview,loss]=action_v6.geometry(x,slow,a,vs,w,ub,ur,old,controller,delta,lambda);
                        end
                    else
                        [candidate,id,frac,log,~,loss]=feedback_v3.solve(x,fit,ks,vs,w,ub,ur,old,controller);
                    end
                    if self.intervention=="joint"
                        self.speedTarget=ref;
                        self.variant9="deep";
                        [la,sh,~,vel]=horizon10.update(self,preview);
                        self.variant9="trust";
                        sh.support=cumprod(1./(1+sh.lev));wt=sh.support;wt(1:5)=1./(1+sh.lev(1:5));
                        vv=vs;vv(1:10)=max(.3,min(3.4,vs(1:10)+wt'.*(vel(:)-vs(1:10))));
                        [~,~,~,~,~,loss]=trust10.geometry(x,slow,a,vv,w,ub,ur,old,controller,delta,la,sh);
                    end
                    loss=loss+sum(.985.^(0:15))*25*(.05/.2)^2*(ref-self.refNom)^2;
                    self.extra(j+3)=loss;
                    if j==1 || loss<minimum
                        winner=ref;u=candidate;which=id;actual=frac;rec=log;self.speedTarget=ref;minimum=loss;chosenV=vs;
                        self.support=[lambda(:);plan(:);preview(:)]';
                    end
                end
                self.speedTarget=winner;initial=u;
                self.stage1=self.support;
                firstPlan=reshape(self.stage1(33:64),16,2);
                baseV=chosenV(1:5);allV=chosenV;
                for pass=1:(1+double(any(self.variant9==["repeat","repeatObs","coupledTwice","deepTwice"])))
                    if any(self.variant9==["sync","repeat","cruise"])
                        [lambda,shift,self.lookup,velocity]=sync8.update(self,plan,lambda,firstPlan);
                    elseif any(self.variant9==["direct","history","pure","smooth","body"])
                        [lambda,shift,self.lookup,velocity]=history9.update(self,firstPlan);
                    else
                        assert(self.variant9=="trust")
                        self.variant9="deep";
                        if self.intervention=="static",self.variant9="stop10";end
                        [lambda,shift,self.lookup,velocity,self.latent]=horizon10.update(self,firstPlan);
                        self.variant9="trust";
                        shift.support=cumprod(1./(1+shift.lev));
                    end
                    if isstruct(shift)
                        m=numel(velocity);r=1:m;
                        if self.variant9~="lateral"
                            chosenV(r)=max(.3,min(3.4,allV(r)+(velocity(:)-allV(r))./(1+shift.lev')));
                        end
                        tail=6:m;
                        chosenV(tail)=max(.3,min(3.4,allV(tail)+shift.support(tail)'.*(velocity(tail)'-allV(tail))));
                        self.extended(1:16)=allV;self.extended(17:32)=chosenV;
                        self.extended(33:48)=firstPlan(:,2);self.extended(49:48+m)=shift.lev;
                        self.extended(65:64+7*m)=shift.dyn;
                        self.extended(177:176+m)=velocity;
                        self.extended(193:208)=firstPlan(:,1);
                    end
                    h=self.lookup(21:25)';
                    chosenV(1:5)=max(.3,min(3.4,baseV+(reshape(velocity(1:5),[],1)-baseV)./(1+h)));
                    self.trackSpeed=[baseV',chosenV(1:5)'];
                    if isstruct(shift)
                        [u,which,actual,rec,preview]=trust10.geometry(x,slow,a,chosenV,w,ub,ur,old,controller,delta,lambda,shift);
                    elseif size(shift,1)==6
                        [u,which,actual,rec,preview]=lookup_v8.geometry(x,slow,a,chosenV,w,ub,ur,old,controller,delta,lambda,shift);
                    else
                        [u,which,actual,rec,preview]=history9.geometry(x,slow,a,chosenV,w,ub,ur,old,controller,delta,lambda,shift);
                    end
                    firstPlan=preview;
                end
                self.support=[lambda(:);plan(:);preview(:)]';
                if self.intervention=="stage" || (self.intervention=="first" && self.switches==0),u=initial;end
                self.switches=self.switches+1;
                self.extra(2)=self.speedTarget;
                vals(1:numel(rec))=rec;first(which)=u;target=NaN;
            end
            assert(isfinite(u)&&abs(u)<=1.05+1e-11&&abs(u-last)<=.105+1e-11);
            self.alpha=actual;self.base.commitApplied(u,a);self.rl.commitApplied(u);
            entry=struct('x',x,'fit',fit,'version',version,'speed',a.v,'k',a.k(1),'applied',u);
            self.memory=[self.memory,entry];self.memory=self.memory(max(1,end-9):end);
            self.previous=u;self.lastTime=t;
            self.audit=[w,em,er,old,which,target,actual,which>9,vals,first,nan(1,19)];
            d=struct('uBase',ub,'uRL',ur,'alpha',actual,'rlValid',rOK,'mheValid',bOK,...
                'epsM',em0,'epsR',self.rl.epsR,'sigma',self.rl.sigma,'ey',a.e,'heading',a.h,...
                'lead',max(abs(a.k(1:11))),'exc',NaN,'advantage',NaN,'phase',NaN,'surprise',NaN,'n',self.rl.transitions,...
                'modelVersion',version,'valueVersion',self.rl.valueVersion,'td',self.rl.ledger(3),...
                'value',self.rl.ledger(2),'reward',self.rl.ledger(1),'baseMs',self.base.solveMs,...
                'fallback',self.base.fallback,'totalMs',1000*toc(started));
        end
    end
end
