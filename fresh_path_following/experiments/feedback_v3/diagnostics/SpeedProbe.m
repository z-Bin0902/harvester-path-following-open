classdef SpeedProbe < counterfactual_v2.Controller
    % Dual-track research policy. Inputs contain only measured navigation,
    % public path samples, previous applied input and the interaction clock.
    properties
        mode
        memory=struct('x',{},'fit',{},'version',{},'speed',{},'k',{},'applied',{})
        audit
        adoption=[]
        deployed=[]
        integral=0
        mid=2
        keepNominalTurn=false
        keepNominalSpeed=false
        speedTarget=2
        previousGap=NaN
        oldSpeed=NaN
        oldDelta=NaN
        gram=.04
        rhs=.008
        extra
    end
    methods
        function self=SpeedProbe(seed,mode)
            self@counterfactual_v2.Controller("dualtrack",seed,false);
            self.mode=string(mode);
            assert(ismember(self.mode,["plan","loop","wide","lq","free","fork","shared","hull","grid","select","delay","joint","progress","slow","match","common","novalue","jointNV"]));
        end
        function [u,d]=step(self,nav,path,t)
            assert(isequal(sort(fieldnames(path)),{'samples';'spacing'}));
            validateattributes(nav,{'double'},{'size',[8 1],'finite','real'});
            assert(isfinite(t)&&(isinf(self.lastTime)||abs(t-self.lastTime-.2)<1e-7));
            started=tic;last=self.previous;
            if isempty(self.rl),self.rl=adaptive_shared.ShadowValueRL(self.chassis,self.seed,path);end
            a=self.rl.observe(nav,last);self.base.observe(nav,a,last,path);
            version=self.rl.modelVersion;live=self.rl.model;
            if self.mode=="select" || self.mode=="delay"
                [self.adoption,self.rl.model]=feedback_v3.adopt(self.adoption,a.z,last,live,self.rl.transitions,self.mode);
                version=self.adoption.version;
            end
            self.deployed=self.rl.model;self.speedTarget=2;
            controller=self.mode;
            if ismember(controller,["select","delay","joint","progress","slow","match","novalue","jointNV"]),controller="hull";end
            self.extra=[version,2,NaN,NaN,NaN,NaN];
            [ub,em0,bOK]=self.base.propose(a,self.limits);
            value=self.rl.weights;
            if self.mode=="novalue" || self.mode=="jointNV",self.rl.weights=zeros(16,1);end
            [ur,rOK]=self.rl.propose(t);self.rl.weights=value;
            fit=feedback_v3.Policy.pair(self.base.trackFit,self.rl.model);
            x=[a.e;a.h;a.z;last;1];
            [w,em,er]=self.reliability(x,a);
            ready=self.rl.transitions>20 && numel(self.rl.nextPlan)>=13 && rOK && bOK;
            old=self.alpha;target=0;actual=max(0,old-.15);u=ub;which=0;
            vals=nan(1,15);first=vals;endpoints=nan(1,4);full=vals;
            if ready && ismember(controller,["fork","shared","hull","grid","common"])
                k=[a.k(1:16),a.k(2:17)]';v=self.speedPreview();
                if ismember(self.mode,["joint","progress","slow","match","jointNV"])
                    % Estimate the local common-command response from the
                    % measured acceleration and *previously applied* mid.
                    gap=self.mid-self.oldSpeed;dv=a.v-self.oldSpeed;
                    if isfinite(self.previousGap)
                        dg=gap-self.previousGap;
                        self.gram=.989*self.gram+dg^2;self.rhs=.989*self.rhs+dg*(dv-self.oldDelta);
                    end
                    self.previousGap=gap;self.oldSpeed=a.v;self.oldDelta=dv;
                    slope=max(0,min(1,self.rhs/self.gram));self.extra(3)=slope;
                    refs=2;
                    if self.mode=="joint" || self.mode=="jointNV",refs=[2 1.8 1.6];end
                    if self.mode=="slow",refs=1.8;end
                    if self.mode=="match",refs=1.999;end
                    minimum=Inf;
                    for j=1:numel(refs)
                        ref=refs(j);
                        [vs,ks]=feedback_v3.velocity(a,v,ref,self.mid,self.integral,slope);
                        [candidate,id,frac,log,~,loss]=feedback_v3.solve(x,fit,ks,vs,w,ub,ur,old,controller);
                        loss=loss+sum(.985.^(0:15))*25*(.05/.2)^2*(ref-2)^2;
                        self.extra(j+3)=loss;
                        if j==1,normalU=candidate;normalRecord=log;end
                        if j==1 || loss<minimum
                            u=candidate;which=id;actual=frac;rec=log;self.speedTarget=ref;minimum=loss;
                        end
                    end
                    % Change only the selected output. Both optimization
                    % problems are always evaluated on this branch's history.
                    if self.keepNominalTurn,u=normalU;rec=normalRecord;end
                    if self.keepNominalSpeed,self.speedTarget=2;end
                    self.extra(2)=self.speedTarget;
                else
                    [u,which,actual,rec]=feedback_v3.solve(x,fit,k,v,w,ub,ur,old,controller);
                end
                vals(1:numel(rec))=rec;first(which)=u;target=NaN;
                if which<=9,target=(which-1)/8;end
            elseif ready
                [mp,rp]=self.plans(ub,ur,rOK);
                [actions,aa]=self.candidates(mp,rp,last,old,(0:8)/8);
                [flag,criterion]=feedback_v3.Policy.options(self.mode);
                if flag==2,actions=[actions,mp,rp];end
                k=[a.k(1:16),a.k(2:17)]';v=self.speedPreview();
                y=feedback_rollout(x,fit,k,v,actions,[flag;w]);
                [which,cost]=feedback_v3.Policy.choose(y,criterion,aa(1,:),old);
                if which<=9
                    actual=aa(1,which);target=(which-1)/8;
                else
                    % Direct action bypasses the allocation, never the actuator limits.
                    % Keep allocation memory so no artificial share enters next tick.
                    actual=old;target=NaN;
                end
                first(1:numel(cost))=reshape(y(13,1,:),1,[]);
                vals(1:numel(cost))=cost;full(1:numel(cost))=reshape(y(15,end,:),1,[]);
                u=first(which);endpoints=y([1,3,7,9],end,which)';
            end
            assert(isfinite(u)&&abs(u)<=1.05+1e-11&&abs(u-last)<=.105+1e-11);
            self.alpha=actual;
            self.base.commitApplied(u,a);self.rl.commitApplied(u);self.rl.model=live;
            entry=struct('x',x,'fit',fit,'version',version,'speed',a.v,'k',a.k(1),'applied',u);
            self.memory=[self.memory,entry];self.memory=self.memory(max(1,end-9):end);
            self.previous=u;self.lastTime=t;
            self.audit=[w,em,er,old,which,target,actual,which>9,vals,first,full,endpoints];
            d=struct('uBase',ub,'uRL',ur,'alpha',actual,'rlValid',rOK,'mheValid',bOK, ...
                'epsM',em0,'epsR',self.rl.epsR,'sigma',self.rl.sigma,'ey',a.e,'heading',a.h, ...
                'lead',max(abs(a.k(1:11))),'exc',NaN,'advantage',NaN,'phase',NaN,'surprise',NaN,'n',self.rl.transitions, ...
                'modelVersion',self.rl.modelVersion,'valueVersion',self.rl.valueVersion,'td',self.rl.ledger(3), ...
                'value',self.rl.ledger(2),'reward',self.rl.ledger(1),'baseMs',self.base.solveMs, ...
                'fallback',self.base.fallback,'totalMs',1000*toc(started));
        end
        function [w,em,er]=reliability(self,x,a)
            h=self.memory;w=1;em=NaN;er=NaN;
            if isempty(h)||h(1).version<1,return;end
            states=[[h.x],x];speeds=[[h.speed],a.v];curves=[[h.k],a.k(1)];
            ks=[curves(1:end-1);curves(2:end)];v=.5*(speeds(1:end-1)+speeds(2:end));
            y=feedback_rollout(h(1).x,h(1).fit,ks,v,[h.applied]',[0;1]);
            observed=states(1:4,2:end);scales=[.10;.10;.35;.45];
            em=mean(((y(1:4,:)-observed)./scales).^2,'all');
            er=mean(((y(7:10,:)-observed)./scales).^2,'all');
            w=(er+.01)/(em+er+.02);
        end
    end
    methods(Static)
        function fit=pair(theta,learned)
            % MHE gain/bias were fitted on command u. Both branches use the
            % same measured state definition and propagate all fitted outputs.
            physical=learned;
            physical(:,1)=.45*[-1;0;0;theta(1);0;theta(2)];
            physical(:,2)=.45*[0;-1;0;2.3*theta(1);0;2.3*theta(2)];
            fit=cat(3,physical,learned);
        end
        function [flag,criterion]=options(mode)
            flag=double(mode~="plan")+double(ismember(mode,["wide","free"]));
            criterion=14+double(ismember(mode,["lq","free"]));
        end
        function [ix,cost]=choose(y,criterion,alpha,old)
            cost=reshape(y(criterion,end,:),1,[]);assert(all(isfinite(cost)));
            m=min(cost);tied=find(cost<=m+1e-12*(1+abs(m)));
            % Prefer an equivalent existing blend, then least authority movement.
            priority=[abs(alpha-old),ones(1,numel(cost)-9)];
            [~,p]=min(priority(tied));ix=tied(p);
        end
    end
end
