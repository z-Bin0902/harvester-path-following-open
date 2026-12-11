classdef ValueTrack < matlab.mixin.Copyable
    % All mutable properties are numeric arrays or value objects. A copy can
    % start a counterfactual drive without sharing learner or planner state.
    properties
        arm; path; index=1; cold; phase; cfg
        modelGram=diag([.012,.012,.012,.004,.004,.035]); modelRhs=zeros(6,3)
        model=zeros(6,3); previousState=[]; previousD=0; olderD=0
        transitions=0; modelVersion=0; warm=zeros(28,1); meanCommand=2; speedBias=0
        weights=zeros(16,1); target=zeros(16,1); valueGram=zeros(16); valueRhs=zeros(16,1)
        featureRing=zeros(16,12); costRing=zeros(12,1); valueSamples=0; valueVersion=0
        learning=true; exploration=true; learnValue=true; current
    end
    methods
        function obj=ValueTrack(arm,seed,road,cfg)
            obj.arm=string(arm);obj.path=road;obj.cfg=cfg;
            random=RandStream('mt19937ar','Seed',seed);
            obj.cold=.006*randn(random,1,3);obj.phase=2*pi*rand(random);
        end
        function d=observe(obj,nav)
            [obj.index,s,e,heading]=track_project(obj.path,nav(1:2),obj.index);
            h=atan2(sin(nav(3)-heading),cos(nav(3)-heading));v=nav(4);
            table=obj.path.samples;stations=s+(0:38)'*.2*max(v,.2);
            i=min(size(table,1)-1,1+floor(stations/obj.path.spacing));
            fraction=max(0,min(1,(stations-table(i,1))./(table(i+1,1)-table(i,1))));
            k=table(i,5)+fraction.*(table(i+1,5)-table(i,5));k(stations>table(end,1))=0;
            z=[nav(6);nav(5);.5*(nav(8)-nav(7))];
            f=dualtrack_value_plan([e;h;z(1);z(2);v;k(1);mean(k(2:11))]);
            cost=NaN;td=NaN;targetCost=NaN;
            if ~isempty(obj.previousState)
                if obj.learning
                    phi=[obj.previousState;obj.previousD;obj.olderD;1];
                    obj.modelGram=.989*obj.modelGram+phi*phi';
                    obj.modelRhs=.989*obj.modelRhs+phi*(z-obj.previousState)';
                    obj.transitions=obj.transitions+1;
                    if mod(obj.transitions,10)==0
                        obj.model=obj.modelGram\obj.modelRhs;obj.modelVersion=obj.modelVersion+1;
                    end
                end
                lateralRate=v*sin(h)+z(2)*cos(h);
                delta=(obj.previousD-obj.olderD)*(.5585053606/1.05);
                cost=25*(1+2*min(1,k(1)^2/.0324))*e^2+.18*h^2+2*lateralRate^2+10*delta^2;
                if obj.learning && obj.learnValue
                    [td,targetCost]=obj.updateValue(f,cost);
                end
            end
            if obj.learning && obj.learnValue
                obj.featureRing(:,mod(obj.transitions,12)+1)=f;
            end
            obj.previousState=z;
            obj.current=struct('s',s,'e',e,'h',h,'v',v,'k',k,'z',z);
            d=[-cost,-obj.weights'*f,td,targetCost,obj.valueVersion,obj.valueSamples];
        end
        function [td,y]=updateValue(obj,nextFeature,cost)
            % The transition ending now closes one real measured stage cost.
            n=12;g=.985;idx=obj.transitions;
            obj.costRing(mod(idx-1,n)+1)=cost;td=NaN;y=NaN;
            if idx<n,return;end
            start=idx-n;f=obj.featureRing(:,mod(start,n)+1);
            slots=mod(start:start+n-1,n)+1;
            y=(g.^(0:n-1))*obj.costRing(slots)+g^n*(obj.target'*nextFeature);
            td=y-obj.weights'*f;
            obj.valueGram=.9985*obj.valueGram+f*f';obj.valueRhs=.9985*obj.valueRhs+f*y;
            obj.valueSamples=obj.valueSamples+1;
            if mod(idx,10)~=0 || obj.valueSamples<20,return;end
            w=(obj.valueGram+2*eye(16))\obj.valueRhs;
            % Bound curvature of the estimated cost in poorly excited directions.
            P=zeros(5);q=0;
            for i=1:5
                for j=i:5,q=q+1;P(i,j)=w(q);P(j,i)=w(q);end
            end
            [U,L]=eig(P,'vector');P=U*diag(min(30,max(0,L)))*U';q=0;
            for i=1:5
                for j=i:5,q=q+1;w(q)=P(i,j);end
            end
            w(16)=min(100,max(0,w(16)));
            obj.weights=w;obj.target=.85*obj.target+.15*w;obj.valueVersion=obj.valueVersion+1;
        end
        function [cmd,log,diagnostics]=choose(obj,t)
            a=obj.current;old=obj.previousD;z=a.z;
            details=[NaN;0;NaN;NaN;0;0];
            if obj.modelVersion==0
                demand=obj.cold*[a.e;a.h;1];
            else
                gain=0;margin=0;precision=zeros(6);
                if ismember(obj.arm,["critic","both"]),gain=obj.cfg.gain;end
                if obj.exploration && t>=4 && ismember(obj.arm,["active","both"])
                    margin=obj.cfg.margin;precision=obj.modelGram\eye(6);
                end
                [plan,details]=dualtrack_value_plan(obj.model,[a.e;a.h;z;old],a.k(2:29),a.v,obj.warm, ...
                    obj.weights,precision,[gain;margin;mean(a.k(30:39))]);
                obj.warm=[plan(2:end);plan(end)];demand=plan(1);
            end
            if obj.exploration && t<4,demand=demand+.0827*sin(2*pi*t/2.6+obj.phase);end
            d=max(-1.05,min(1.05,old+max(-.105,min(.105,demand-old))));
            obj.olderD=old;obj.previousD=d;
            obj.speedBias=max(-.24,min(.55,obj.speedBias+.045*(2-a.v)));
            u=2+.48*(2-a.v)+obj.speedBias;
            mid=max(1.30,min(2.70,obj.meanCommand+max(-.09,min(.09,u-obj.meanCommand))));
            obj.meanCommand=mid;cmd=[mid-d;mid+d];
            log=[a.s,a.e,a.h,demand,d,mid,obj.modelVersion,obj.transitions];
            diagnostics=details';
        end
        function par=parameters(obj)
            par=struct('model',obj.model,'weights',obj.weights,'modelVersion',obj.modelVersion, ...
                'valueVersion',obj.valueVersion,'transitions',obj.transitions,'valueSamples',obj.valueSamples);
        end
        function restoreFrozen(obj,par)
            names=fieldnames(par);
            for j=1:numel(names),obj.(names{j})=par.(names{j});end
            obj.learning=false;obj.exploration=false;
        end
    end
end
