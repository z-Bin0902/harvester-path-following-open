classdef TrackController < handle
    % Public interface only: navigation, encoders, previous commands and known route.
    properties
        arm; learner; cfg; path; index=1; lastD=0; lastMean=2; bias=0
        gram=diag([.012,.012,.012,.004,.004,.035]); rhs=zeros(6,3)
        coef=zeros(6,3); zold=[]; oldD=0; olderD=0; count=0; version=0
        warm=zeros(28,1); phase; cold; cutoff
    end
    methods
        function obj=TrackController(arm,seed,road,n,policy)
            obj.arm=string(arm);
            % Only reference samples and curvature primitives cross this boundary.
            obj.path=road;
            rs=RandStream('mt19937ar','Seed',seed);
            obj.cold=.006*randn(rs,1,3);obj.phase=2*pi*rand(rs);obj.cutoff=Inf;
            if ismember(obj.arm,["freeze20","io20"]),obj.cutoff=20;end
            spec=policy.learner;ref=reference_config();lim=controller_config();
            obj.cfg=struct('Ts',.2,'action_upper_rad',lim.uMax,'action_lower_rad',-lim.uMax, ...
              'action_step_rad',.2*lim.rateMax,'velocity_to_control_point_m',0, ...
              'scale',struct('epsi_rad',pi/2,'vx_m_s',2,'vy_m_s',1,'yaw_rate_rad_s',1,'delta_rad',lim.uMax,'kappa_m_inv',ref.kappaMagMax));
            if ismember(obj.arm,["online","freeze20"])
                job=policy.selection;job.parent='';job.chain_seed=seed;job.rule='online';job.budget=obj.cutoff;
                obj.learner=ForecastOmega(obj.cfg,spec,job,road.segments,n);
            end
        end
        function [cmd,log]=step(obj,nav,t)
            [obj.index,s,e,heading]=track_project(obj.path,nav(1:2),obj.index);
            h=atan2(sin(nav(3)-heading),cos(nav(3)-heading));v=nav(4);
            sample=obj.path.samples;idx=min(size(sample,1)-1,1+floor((s+(0:28)'*.2*max(v,.2))/obj.path.spacing));
            stations=s+(0:28)'*.2*max(v,.2);
            a=max(0,min(1,(stations-sample(idx,1))./(sample(idx+1,1)-sample(idx,1))));
            k=sample(idx,5)+a.*(sample(idx+1,5)-sample(idx,5));k(stations>sample(end,1))=0;
            old=obj.lastD;actualDiff=(nav(8)-nav(7))*.5;
            if ismember(obj.arm,["online","freeze20"])
                cfg=obj.cfg;delta=actualDiff/1.05*cfg.action_upper_rad;
                z=zeros(22,1);z(1:7)=[e/2;h/(pi/2);v/2;nav(5);nav(6);delta/cfg.scale.delta_rad;k(1)/cfg.scale.kappa_m_inv];
                z(10:22)=k(2:14)/cfg.scale.kappa_m_inv;
                prev=old/1.05*cfg.action_upper_rad;
                action=obj.learner.request(t,z,s,e,true,1,prev,[]);
                angle=rl_td3_preview_action(action,prev,cfg);obj.learner.issued(t,angle);
                demand=angle/cfg.action_upper_rad*1.05;
                obj.version=obj.learner.version;obj.count=obj.learner.count;
            elseif ismember(obj.arm,["io","io20"])
                state=[nav(6);nav(5);actualDiff];
                if ~isempty(obj.zold) && t<=obj.cutoff+1e-8
                    feature=[obj.zold;obj.oldD;obj.olderD;1];
                    obj.gram=.989*obj.gram+feature*feature';obj.rhs=.989*obj.rhs+feature*(state-obj.zold)';
                    obj.count=obj.count+1;
                    if mod(obj.count,10)==0,obj.coef=obj.gram\obj.rhs;obj.version=obj.version+1;end
                end
                if obj.version==0,demand=obj.cold*[e;h;1];
                else
                    [plan,~]=dualtrack_io_plan(obj.coef,[e;h;state;old],k(2:end),v,obj.warm);
                    obj.warm=[plan(2:end);plan(end)];demand=plan(1);
                end
                if t<4,demand=demand+.0827*sin(2*pi*t/2.6+obj.phase);end
                obj.zold=state;obj.olderD=obj.oldD;
            elseif obj.arm=="geometry"
                % Pure pursuit of the measured header course. Fixed assumed half spacing 0.95 m.
                look=3.8;targetStation=min(sample(end,1),s+look);
                j=min(size(sample,1)-1,floor(targetStation/obj.path.spacing)+1);
                f=(targetStation-sample(j,1))/(sample(j+1,1)-sample(j,1));
                xy=sample(j,2:3)'+f*(sample(j+1,2:3)-sample(j,2:3))';
                err=atan2(xy(2)-nav(2),xy(1)-nav(1))-nav(3)-atan2(nav(5),max(.25,v));
                demand=.95*2*max(.4,v)*sin(err)/max(1,hypot(xy(1)-nav(1),xy(2)-nav(2)));
            else,error('dualtrack:arm','Unknown controller.');end
            d=max(-1.05,min(1.05,old+max(-.105,min(.105,demand-old))));
            if ismember(obj.arm,["io","io20"]),obj.oldD=d;end
            % Common speed governor sees measured forward speed only.
            obj.bias=max(-.24,min(.55,obj.bias+.045*(2-v)));
            u=2+.48*(2-v)+obj.bias;
            mid=max(1.30,min(2.70,obj.lastMean+max(-.09,min(.09,u-obj.lastMean))));
            obj.lastD=d;obj.lastMean=mid;cmd=[mid-d;mid+d];
            log=[s,e,h,demand,d,mid,obj.version,obj.count];
        end
    end
end
