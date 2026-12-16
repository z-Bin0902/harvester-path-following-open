classdef Core < ValueTrack
    % Responses and 12-step value targets are fitted to measured, applied actions.
    properties (SetAccess=private)
        scale
        firstGram
        expected=[]
        epsR=NaN
        sigma=0
        committed=0
        nextPlan=[]
        ledger=[]
        speedHistory=[]
        speedGram=.01*eye(8)
        speedRhs=zeros(8,1)
        speedFit=zeros(8,1)
        predictionReady=false
    end
    methods
        function self=Core(chassis,seed,road)
            self@ValueTrack("critic",seed,road,struct('gain',1,'margin',0));
            self.exploration=false;
            self.scale=1;
            if string(chassis)=="wheeled",self.scale=-deg2rad(32)/1.05;end
            self.firstGram=self.modelGram;
        end
        function info=observe(self,nav,uPrevious)
            assert(abs(uPrevious-self.committed)<=1e-13,'adaptive_shared:history','Previous actuation differs from the committed command.');
            if ~isempty(self.expected)
                self.epsR=norm(([nav(6);nav(5)]-self.expected(1:2))./[.35;.45]);
            end
            if ~isempty(self.speedHistory)
                phi=self.speedHistory([1 2 4 7 11 16 21 26])-2;
                if self.learning
                    self.speedGram=.998*self.speedGram+phi*phi';
                    self.speedRhs=.998*self.speedRhs+phi*(nav(4)-self.speedHistory(1));
                end
                self.speedHistory=[nav(4);self.speedHistory(1:25)];
            else
                self.speedHistory=nav(4)*ones(26,1);
            end
            self.ledger=observe@ValueTrack(self,nav);
            if self.learning&&self.transitions>0&&mod(self.transitions,10)==0,self.speedFit=self.speedGram\self.speedRhs;end
            G=self.modelGram-.989^self.transitions*self.firstGram;
            self.sigma=max(0,min(eig((G+G')/2)));
            info=self.current;
        end
        function [u,valid]=propose(self,~)
            a=self.current;
            if self.modelVersion==0
                demand=self.cold*[a.e;a.h;1];self.nextPlan=[];
            else
                future=zeros(28,1);hist=self.speedHistory;
                for j=1:28
                    dv=max(-.13,min(.13,self.speedFit'*(hist([1 2 4 7 11 16 21 26])-2)));
                    next=max(1,min(3,hist(1)+dv));future(j)=.5*(hist(1)+next);hist=[next;hist(1:end-1)];
                end
                [plan,~]=value_forecast_plan(self.model,[a.e;a.h;a.z;self.previousD],a.k(2:29), ...
                    a.v,self.warm,self.weights,zeros(6),[self.cfg.gain;0;mean(a.k(30:39))],future);
                self.nextPlan=plan;demand=plan(1);
            end
            d=max(-1.05,min(1.05,self.previousD+max(-.105,min(.105,demand-self.previousD))));
            u=self.scale*d;valid=isfinite(u);
        end
        function commitApplied(self,u)
            d=u/self.scale;
            assert(isfinite(d)&&abs(d)<=1.05+1e-12&&abs(d-self.previousD)<=.105+1e-12);
            if ~isempty(self.nextPlan)
                % Reproject the remaining warm plan about the action that reached the vehicle.
                tail=[self.nextPlan(2:end);self.nextPlan(end)];last=d;
                for j=1:numel(tail),tail(j)=min(last+.105,max(last-.105,tail(j)));last=tail(j);end
                self.warm=tail;
            end
            self.expected=self.current.z+self.model'*[self.current.z;d;self.previousD;1];
            self.predictionReady=self.modelVersion>0;
            self.olderD=self.previousD;self.previousD=d;self.committed=u;
        end
    end
end
