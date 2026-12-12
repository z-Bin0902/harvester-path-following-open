classdef LegacyForkController < matlab.mixin.Copyable
    properties
        testAuthority=NaN
        appliedAlpha=0
    end
    properties (SetAccess=private)
        chassis
        arm
        base
        rl
        authority
        limits
        trust=[]
        previous=0
        lastTime=-Inf
        seed
        scheduledEnds=[]
        exitTime=[]
    end
    methods
        function self=LegacyForkController(chassis,seed,arm,schedule)
            arguments
                chassis (1,1) string {mustBeMember(chassis,["wheeled","dualtrack"])}
                seed (1,1) double = 43193
                arm (1,1) string {mustBeMember(arm,["dynamic","zero","one","half","three","schedule"])} = "dynamic"
                schedule (:,:) double = []
            end
            self.chassis=chassis;self.arm=arm;self.seed=seed;
            maximum=1.05;if chassis=="wheeled",maximum=deg2rad(32);end
            self.limits=struct('alpha_max',1,'command_max_rad',maximum,'command_increment_max_rad',maximum/10);
            self.base=adaptive_shared.LowPriorBaseline(chassis);self.authority=adaptive_shared.DynamicAuthority();
            if arm=="schedule"
                assert(size(schedule,2)==4&&~isempty(schedule),'Station-based comparator needs the four surveyed boundaries.');
                self.scheduledEnds=schedule;self.exitTime=nan(size(schedule,1),1);
            end
        end
        function [u,d]=step(self,meas,path,t)
            % The public road contains reference samples and their spacing only.
            assert(isstruct(path)&&isequal(sort(fieldnames(path)),{'samples';'spacing'}),'adaptive_shared:road','Only path samples and spacing are accepted.');
            validateattributes(meas,{'double'},{'size',[8 1],'finite','real'});
            assert(isfinite(t)&&(isinf(self.lastTime)||abs(t-self.lastTime-.2)<1e-7),'adaptive_shared:clock','Expected successive 0.2 s samples.');
            clock=tic;previous=self.previous;
            if isempty(self.rl),self.rl=adaptive_shared.ShadowValueRL(self.chassis,self.seed,path);end
            a=self.rl.observe(meas,previous);self.base.observe(meas,a,previous,path);
            [ub,epsM,mheValid]=self.base.propose(a,self.limits);[ur,rlValid]=self.rl.propose(t);
            lead=max(abs(a.k(1:11)));alpha=self.authority.step(self.rl.transitions,self.rl.sigma, ...
                epsM,self.rl.epsR,lead,a.e,mheValid&&rlValid);
            if self.arm~="dynamic"
                switch self.arm
                    case "zero",alpha=0;
                    case "one",alpha=1;
                    case "half",alpha=.5;
                    otherwise
                        cfg=struct('alpha_initial',.2,'alpha_max',.8,'trust_window',3,'trust_weights',[1;4], ...
                            'trust_threshold',.5,'trust_eta',.1);
                        [self.trust,detail]=fusion_trust_step([a.e;a.h],self.trust,cfg);
                        alpha=detail.alpha_current;
                        if self.arm=="schedule"
                            for i=1:size(self.scheduledEnds,1)
                                g=self.scheduledEnds(i,:);
                                if a.s>=g(4)&&isnan(self.exitTime(i)),self.exitTime(i)=t;end
                                if a.s>=g(1)-6 && a.s<g(3)
                                    alpha=.8*double((g(2)-a.s)/max(.1,a.v)<=2);
                                elseif isfinite(self.exitTime(i))&&t<self.exitTime(i)+6
                                    alpha=0;
                                end
                            end
                        end
                end
            end
            if isfinite(self.testAuthority)
                alpha=self.appliedAlpha+max(-.15,min(.15,self.testAuthority-self.appliedAlpha));
            end
            alpha=self.appliedAlpha+max(-.15,min(.15,alpha-self.appliedAlpha));
            self.appliedAlpha=alpha;
            mix=fusion_command_mix(ub,ur,previous,alpha,self.limits);u=mix.command_rad;
            self.base.commitApplied(u,a);self.rl.commitApplied(u);self.previous=u;self.lastTime=t;
            detail=self.authority.detail;
            d=struct('previous',previous,'uBase',ub,'uRL',ur,'alpha',mix.alpha_used,'rlValid',mix.rl_valid, ...
                'mheValid',mheValid,'epsM',epsM,'epsR',self.rl.epsR,'sigma',self.rl.sigma,'station',a.s, ...
                'ey',a.e,'heading',a.h,'lead',lead,'exc',detail(1),'advantage',detail(2),'phase',detail(3), ...
                'surprise',detail(4),'n',self.rl.transitions,'modelVersion',self.rl.modelVersion, ...
                'valueVersion',self.rl.valueVersion,'td',self.rl.ledger(3),'value',self.rl.ledger(2),'reward',self.rl.ledger(1), ...
                'baseMs',self.base.solveMs,'fallback',self.base.fallback,'totalMs',1000*toc(clock));
        end
    end
    methods (Access=protected)
        function other=copyElement(self)
            other=copyElement@matlab.mixin.Copyable(self);other.base=copy(self.base);other.authority=copy(self.authority);
            if ~isempty(self.rl),other.rl=copy(self.rl);end
        end
    end
end
