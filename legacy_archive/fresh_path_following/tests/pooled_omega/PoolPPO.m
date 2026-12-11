classdef PoolPPO < handle
    % One on-policy actor with optional sensor history. No plant state enters this class.
    properties
        state; net; cfg; mode; obs; lagSource; log; noise; signs; scales
        gate; outTime=Inf; bounds; cursor=1; last=0; finished=false; didFirst=false
        updates=zeros(0,11); windows=zeros(0,5); checks=0; returnSum=0; snapshots
    end
    methods
        function self=PoolPPO(w,job,cfg,segments,duration,scales)
            self.cfg=cfg;self.mode=string(job.mode);self.scales=scales;
            if strlength(string(job.parent))
                previous=load(job.parent,'state');self.state=previous.state;
            else
                self.state=PoolPPO.initial(w,string(job.origin),job.chain_seed);
            end
            self.net=PoolPPO.unpack(self.state.theta);self.snapshots={self.state};
            self.signs=-ones(31,1);self.signs(3)=1;
            n=ceil(duration/.2)+5;
            self.obs=zeros(31,n);self.lagSource=zeros(3,n);self.log=zeros(n,14);
            rng=RandStream('mt19937ar','Seed',job.noise_seed);self.noise=randn(rng,n,1);
            offset=8*(0:job.scene.turns-1);
            self.bounds=segments(1+offset'+[1,4,5,8],1);
            % Vector indexing with a matrix above can return a vector in MATLAB.
            self.bounds=reshape(self.bounds,[],4);self.gate=1;
        end
        function action=request(self,t,x,s,ey,valid,~,prev,native)
            i=round(t/.2)+1;
            if i<=self.last,action=self.log(i,9);return;end
            assert(i==self.last+1);self.last=i;
            self.lagSource(:,i)=[x(1);x(2);prev/self.scales.delta_rad-x(6)];
            prior=i-self.cfg.lag_ticks(:)';
            h=zeros(3,numel(prior));available=prior>0;
            h(:,available)=self.lagSource(:,prior(available));
            z=[x(:);h(:)];self.obs(:,i)=z;
            self.log(i,1:5)=[t,s,ey,x(2)*self.scales.epsi_rad,double(valid)];
            if i>1 && self.log(i-1,5) && ~self.finished
                self.observe(i,valid);
            end
            mu=PoolPPO.forward(self.net,z,self.signs);
            if self.state.ver==0 && self.state.warm && valid
                assert(abs(mu-native)<2e-6,'Pool:Parity','Warm start changed the initial released command.');
                self.checks=self.checks+1;
            end
            explore=self.mode=="train" || (startsWith(self.mode,"first_") && ~self.didFirst);
            eta=double(explore)*self.cfg.sigma*self.noise(i);
            q=mu+eta;action=double(valid)*max(-1,min(1,q));
            self.log(i,6:11)=[mu,eta,q,action,0,prev];
            self.log(i,13:14)=[self.state.ver,native];
        end
        function issued(self,t,u)
            self.log(round(t/.2)+1,10)=u;
        end
        function commit(~,~)
            % Sensor transition and previous action are paired in request before a new action.
        end
        function observe(self,i,valid)
            prev=self.log(i-1,:);now=self.log(i,:);j=self.gate;
            if j<=size(self.bounds,1) && valid && now(2)>=self.bounds(j,4) && isinf(self.outTime)
                self.outTime=now(1);
            end
            inExit=isfinite(self.outTime) && now(1)<=self.outTime+6+1e-8;
            inArc=any(now(2)>=self.bounds(:,2) & now(2)<self.bounds(:,3));
            r=-self.cfg.failure;
            if valid
                progress=max(0,min(2,(now(2)-prev(2))/.4));
                du=(prev(10)-prev(11))/self.scales.step;
                r=.30*progress-(1+.5*inArc+inExit)*.10*min(abs(now(3))/.25,3)^2 ...
                    -.025*min(abs(now(4))/.15,3)^2-.01*min(abs(du),1)^2;
            end
            atGate=isfinite(self.outTime) && now(1)>=self.outTime+6-1e-8;
            if atGate && valid
                use=self.log(1:i,1)>=self.outTime-1e-8;
                t=self.log(use,1);e=self.log(use,3);
                outside=find(abs(e)>.05+1e-12,1,'last');
                kept=isempty(outside);
                if ~kept && outside<numel(t)
                    a=outside;b=a+1;
                    last=t(a)+(t(b)-t(a))*(sign(e(a))*.05-e(a))/(e(b)-e(a));
                    kept=self.outTime+6-last>=1-1e-9;
                end
                r=r+self.cfg.exit_bonus*(2*double(kept)-1);
            end
            self.log(i-1,12)=r;self.returnSum=self.returnSum+r;
            if atGate || ~valid
                self.closeWindow(i-1,atGate);
                if atGate
                    self.didFirst=true;self.gate=j+1;self.outTime=Inf;
                end
                self.finished=~valid;
            end
        end
        function closeWindow(self,lastAction,atGate)
            ix=self.cursor:lastAction;
            ix=ix(self.log(ix,5)>.5);
            self.cursor=lastAction+1;
            if isempty(ix),return;end
            train=self.mode=="train" || (self.mode=="first_update" && atGate && ~self.didFirst);
            self.windows(end+1,:)=[self.log(ix(1),1),self.log(ix(end),1)+.2,self.gate,numel(ix),train];
            if ~train || numel(ix)<6,return;end
            assert(all(self.log(ix,13)==self.state.ver),'Pool:OffPolicy','Invalid behavior version in update.');
            rewards=self.log(ix,12)';g=0;returns=zeros(size(rewards));
            for k=numel(ix):-1:1
                g=rewards(k)+self.cfg.gamma*g;returns(k)=g;
            end
            diff=std(returns,1);if diff<1e-9,return;end
            adv=(returns-mean(returns))/diff;z=self.obs(:,ix);
            behavior=self.log(ix,6)';q=self.log(ix,8)';sg=self.cfg.sigma;clip=self.cfg.clip;
            before=self.state.theta;kl=0;loss=0;epochs=0;
            for ep=1:self.cfg.epochs
                [mu,cache]=PoolPPO.forward(self.net,z,self.signs);
                lograt=((q-behavior).^2-(q-mu).^2)/(2*sg^2);
                ratio=exp(max(-25,min(25,lograt)));
                active=~((adv>0 & ratio>1+clip)|(adv<0 & ratio<1-clip));
                weight=active.*ratio.*adv.*(q-mu)/(sg^2*numel(q));
                grad=PoolPPO.gradient(self.net,cache,weight);
                grad=grad/max(1,norm(grad));
                step=self.state.t+1;m=.9*self.state.m+.1*grad;v=.999*self.state.v+.001*grad.^2;
                delta=self.cfg.rate*(m/(1-.9^step))./(sqrt(v/(1-.999^step))+1e-8);
                accepted=false;
                for h=0:10
                    candidate=self.state.theta+delta/(2^h);net=PoolPPO.unpack(candidate);
                    next=PoolPPO.forward(net,z,self.signs);
                    nextKL=mean((next-behavior).^2)/(2*sg^2);
                    if nextKL<=self.cfg.max_kl
                        self.state.theta=candidate;self.net=net;self.state.t=step;
                        self.state.m=m;self.state.v=v;kl=nextKL;accepted=true;epochs=ep;break;
                    end
                end
                if ~accepted,break;end
            end
            mu=PoolPPO.forward(self.net,z,self.signs);
            ratio=exp(max(-25,min(25,((q-behavior).^2-(q-mu).^2)/(2*sg^2))));
            loss=-mean(min(ratio.*adv,min(1+clip,max(1-clip,ratio)).*adv));
            movement=PoolPPO.unpack(self.state.theta-before);
            if norm(self.state.theta-before)>1e-12,self.state.ver=self.state.ver+1;end
            self.updates(end+1,:)=[self.log(ix(end),1)+.2,self.gate,numel(ix),self.state.ver, ...
                norm(movement.w1,'fro'),norm(movement.w2,'fro'),norm(movement.w3),kl,loss,mean(returns),epochs];
            self.snapshots{end+1}=self.state;
        end
        function trimToMission(self,stop)
            % Simulink can emit controller ticks after the native logical mission end.
            n=find(self.log(1:self.last,1)<=stop+1e-8,1,'last');
            assert(~isempty(n));self.last=n;
            u=self.updates(:,1)<=stop+1e-8;
            self.state=self.snapshots{1+nnz(u)};self.net=PoolPPO.unpack(self.state.theta);
            self.updates=self.updates(u,:);self.snapshots=self.snapshots(1:1+nnz(u));
            self.windows=self.windows(self.windows(:,2)<=stop+1e-8,:);
            self.cursor=1;
            if ~isempty(self.windows)
                self.cursor=round(self.windows(end,2)/.2)+1;
            end
            self.finished=any(self.log(1:max(0,n-1),5)>.5 & self.log(2:n,5)<.5);
            self.returnSum=sum(self.log(1:max(0,n-1),12));self.log(n,12)=0;
            self.checks=nnz(self.state.warm & self.log(1:n,13)==0 & self.log(1:n,5)>.5);
        end
        function finish(self,reason)
            if self.finished || self.last<2,return;end
            if reason=="PATH_END_REACHED"
                self.closeWindow(self.last-1,false);
            elseif ismember(reason,["REFERENCE_INVALID","CONTROLLER_FAULT","TIME_HORIZON_REACHED"])
                k=self.last-1;self.log(k,12)=self.log(k,12)-self.cfg.failure;
                self.returnSum=self.returnSum-self.cfg.failure;self.closeWindow(k,false);
            end
            self.finished=true;
        end
    end
    methods (Static)
        function s=initial(w,origin,seed)
            warm=(origin=="warm");assert(warm || origin=="scratch");
            if warm
                w.w1=[double(w.w1),zeros(64,9)];w.w3=w.w3(:)';
            else
                g=RandStream('mt19937ar','Seed',seed);
                w=struct('w1',randn(g,64,31)*sqrt(2/31),'b1',zeros(64,1), ...
                    'w2',randn(g,64,64)*sqrt(2/64),'b2',zeros(64,1), ...
                    'w3',randn(g,1,64)*(.035/8),'b3',0);
            end
            theta=PoolPPO.pack(w);
            s=struct('theta',theta,'m',zeros(size(theta)),'v',zeros(size(theta)), ...
                't',0,'ver',0,'warm',warm);
        end
        function flat=pack(w)
            flat=[w.w1(:);w.b1(:);w.w2(:);w.b2(:);w.w3(:);w.b3];
        end
        function w=unpack(p)
            w=struct('w1',reshape(p(1:1984),64,31),'b1',p(1985:2048), ...
                'w2',reshape(p(2049:6144),64,64),'b2',p(6145:6208), ...
                'w3',p(6209:6272)','b3',p(6273));
        end
        function [mu,c]=forward(w,x,signs)
            both=[x,x.*signs];h1=max(0,w.w1*both+w.b1);h2=max(0,w.w2*h1+w.b2);
            y=tanh(w.w3*h2+w.b3);n=size(x,2);mu=(y(1:n)-y(n+1:2*n))*.5;
            if nargout>1,c={both,h1,h2,y};end
        end
        function g=gradient(w,c,weight)
            dy=[weight,-weight].*(1-c{4}.^2)*.5;
            d2=(w.w3'*dy).*(c{3}>0);d1=(w.w2'*d2).*(c{2}>0);
            g=PoolPPO.pack(struct('w1',d1*c{1}','b1',sum(d1,2),'w2',d2*c{2}', ...
                'b2',sum(d2,2),'w3',dy*c{3}','b3',sum(dy)));
        end
    end
end
