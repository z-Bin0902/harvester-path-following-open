classdef OnlineSteering < handle
    % One actor per uninterrupted job. Only the final affine layer is trainable.
    properties
        config; mode; weights; theta0; theta; signs; noise; speed; scale
        turns; switches; exitTimes; sums=zeros(1,10); counts=zeros(1,10); potential=0
        last=0; version=0; log; pos; neg; heads; updates
    end
    methods
        function self=OnlineSteering(weights,config,mode,seed,speed,scale,sg,duration)
            self.config=config; self.mode=string(mode); self.weights=weights;
            self.theta0=[weights.w3(:);weights.b3]; self.theta=self.theta0;
            self.signs=-ones(22,1); self.signs(3)=1;
            self.speed=speed; self.scale=scale;
            if size(sg,1)==17
                self.turns=[sg([2 10],1),sg([9 17],1)];
                ix=[4 6 12 14]; self.switches=[sg(ix,1),sum(sg(ix,1:2),2)];
            else
                curves=any(abs(sg(:,3:4))>1e-10,2);
                self.turns=[sg(curves,1),sum(sg(curves,1:2),2)];
                self.switches=zeros(0,2);
            end
            self.exitTimes=inf(size(self.turns,1),1);
            n=ceil(duration/.2)+4;
            rngLocal=RandStream('mt19937ar','Seed',seed);
            self.noise=randn(rngLocal,n,1);
            self.log=zeros(n,17); self.pos=zeros(65,n); self.neg=zeros(65,n);
            self.heads=self.theta0; self.updates=zeros(0,7);
        end
        function a=request(self,t,obs,station,ey,valid,alpha,previous,native)
            i=round(t/.2)+1;
            if i<=self.last, a=self.log(i,11); return; end
            assert(i==self.last+1,'OnlineSteering:Clock','Noncontiguous control clock.');
            x=double(obs(:)); w=self.weights;
            h=max(0,w.w1*[x,x.*self.signs]+w.b1(:));
            h=[max(0,w.w2*h+w.b2(:));1,1];
            self.pos(:,i)=h(:,1); self.neg(:,i)=h(:,2);
            mu0=self.meanAction(self.theta0,h(:,1),h(:,2));
            if valid, assert(abs(mu0-native)<2e-6,'OnlineSteering:Actor','Released actor parity failed.'); end
            mu=native+self.meanAction(self.theta,h(:,1),h(:,2))-mu0;
            eps=self.config.sigma*self.noise(i)*double(self.mode~="frozen");
            q=mu+eps; a=min(1,max(-1,q))*double(valid);
            self.log(i,:)=[t,station,ey,double(valid),alpha,previous,native,mu,eps,q,a,0, ...
                self.version,norm(self.theta-self.theta0),0,0,0];
        end
        function issued(self,t,u)
            self.log(round(t/.2)+1,12)=u;
        end
        function commit(self,t)
            i=round(t/.2)+1;
            if i<=self.last,return;end
            assert(i==self.last+1); self.last=i;
            p=self.log(i,:); old=self.potential;
            if p(4)>.5
                self.exitTimes(p(2)>=self.turns(:,2) & isinf(self.exitTimes))=t;
                turn=any(p(2)>=self.turns(:,1) & p(2)<self.turns(:,2));
                exit=~turn && any(t>=self.exitTimes & t<self.exitTimes+6-1e-9);
                sw=false(1,4);
                for j=1:size(self.switches,1)
                    sw(j)=p(2)>=self.switches(j,1) && p(2)<self.switches(j,2);
                end
                mask=[t<6-1e-9,t>=6-1e-9 && ~turn && ~exit,turn,exit,turn||exit,any(sw),sw];
                self.counts=self.counts+mask; self.sums=self.sums+mask*(100*p(3))^2;
                v=sqrt(self.sums./max(1,self.counts));
                if self.speed==2
                    cost=.48*mean(v(7:10))+.17*max(v(7:10))+.24*v(4)+.08*v(3)+.02*v(2)+.01*v(1);
                else
                    cost=.62*v(5)+.25*v(4)+.08*v(6)+.04*v(2)+.01*v(1);
                end
                self.potential=self.scale*cost;
            end
            self.log(i,15:16)=[old-self.potential,self.potential];
            B=self.config.window;
            if self.mode=="online" && i>B && mod(i-1,B)==0
                self.fitWindow(i-B:i-1,i);
            end
        end
        function fitWindow(self,ix,current)
            cfg=self.config; L=self.log;
            % The action at i earns the next measured potential difference.
            G=zeros(1,numel(ix)); g=0;
            for k=numel(ix):-1:1
                j=ix(k);
                if ~L(j,4) || ~L(j+1,4),g=0;else,g=L(j+1,15)+cfg.gamma*g;end
                G(k)=g;
            end
            use=L(ix,4)>.5 & L(ix+1,4)>.5 & L(ix,5)>1e-12 & L(ix,13)==self.version;
            if nnz(use)<cfg.min_samples,return;end
            ix=ix(use); adv=G(use); sd=std(adv,1);
            if sd<1e-9,return;end
            adv=(adv-mean(adv))/sd;
            P=self.pos(:,ix); N=self.neg(:,ix);
            behavior=L(ix,8)'; samples=L(ix,10)';
            before=self.theta; offset=behavior-self.meanAction(before,P,N);
            for epoch=1:cfg.epochs
                [base,J]=self.meanAction(self.theta,P,N); mu=base+offset;
                ratio=exp(min(30,max(-30,((samples-behavior).^2-(samples-mu).^2)/(2*cfg.sigma^2))));
                active=~((adv>0 & ratio>1+cfg.clip) | (adv<0 & ratio<1-cfg.clip));
                grad=J*((active.*ratio.*adv.*(samples-mu)/(cfg.sigma^2))')/numel(ix);
                step=cfg.learning_rate*grad/max(1,norm(grad));
                for half=0:11
                    next=self.theta+step/(2^half);
                    df=next-self.theta0; next=self.theta0+df*min(1,cfg.max_head_norm/max(norm(df),eps));
                    kl=mean((self.meanAction(next,P,N)+offset-behavior).^2)/(2*cfg.sigma^2);
                    if kl<=cfg.max_kl,self.theta=next;break;end
                end
            end
            change=norm(self.theta-before);
            if change<=1e-12,return;end
            self.version=self.version+1; self.log(current,17)=self.version;
            kl=mean((self.meanAction(self.theta,P,N)+offset-behavior).^2)/(2*cfg.sigma^2);
            self.heads(:,end+1)=self.theta;
            self.updates(end+1,:)=[L(current,1),L(ix(1),1),L(ix(end),1),numel(ix),change,kl,self.version];
        end
        function data=record(self)
            data=struct('columns',{{'time_s','measured_station_m','measured_error_m','valid','alpha','previous_rad', ...
                'released_mu','learned_mu','exploration','sample_before_clip','action','issued_rad','policy_version', ...
                'head_delta_l2','reward_since_last_tick','prefix_cost','updated_after_command'}}, ...
                'ticks',self.log(1:self.last,:),'updates',self.updates,'heads',self.heads, ...
                'update_columns',{{'time_s','first_used_s','last_used_s','eligible_n','step_l2','kl','new_version'}});
        end
    end
    methods (Static)
        function [mu,J]=meanAction(th,P,N)
            a=tanh(th'*P); b=tanh(th'*N); mu=(a-b)/2;
            if nargout>1,J=(P.*(1-a.^2)-N.*(1-b.^2))/2;end
        end
    end
end
