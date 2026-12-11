classdef ShadowBellman < handle
    % Fit a background model on the actual issued actions from the first turn.
    % Both arms drive on identical gains until six seconds past the first turn.
    properties
        before; background; adopt; K; log; features; alternatives; last=0
    end
    properties (Dependent)
        gains; matrices
    end
    methods
        function self=ShadowBellman(cfg,spec,job,segments,n)
            self.adopt=string(job.rule)=="adopt";
            job.rule='turn_in'; self.before=CourseBellman(cfg,spec,job,segments,n);
            job.rule='turn_out'; self.background=CourseBellman(cfg,spec,job,segments,n);
            self.K=self.before.K; self.log=nan(n,15); self.features=nan(n,20);
            self.alternatives=nan(n,6);
        end
        function a=request(self,t,varargin)
            a0=self.before.request(t,varargin{:});
            a1=self.background.request(t,varargin{:});
            k=self.before.last; late=t>=self.background.leftTime+6;
            picked=self.before; a=a0;
            if self.adopt && late, picked=self.background; a=a1; end
            self.log(k,:)=picked.log(k,:); self.log(k,10)=self.background.log(k,10);
            self.features(k,:)=picked.features(k,:); self.last=k;
            self.alternatives(k,:)=[t,a0,a1,self.before.version,self.background.version,late];
        end
        function issued(self,t,u)
            self.before.issued(t,u); self.background.issued(t,u); self.log(self.last,9)=u;
        end
        function commit(~,~)
        end
        function v=get.gains(self), v=self.background.gains; end
        function v=get.matrices(self), v=self.background.matrices; end
    end
end
