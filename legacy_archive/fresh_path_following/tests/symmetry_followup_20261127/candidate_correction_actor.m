classdef candidate_correction_actor < handle
    % Per-rollout FG-supervised residual with one prior enabled sensor sample.
    % The 5 Hz S-function caches predictions for repeated evaluations of a tick.
    properties (SetAccess=private)
        base
        params
        previous = []
    end
    methods
        function self=candidate_correction_actor(actor,weightFile)
            self.base=actor;
            self.params=jsondecode(fileread(weightFile));
            assert(self.params.step_limit==.25 && numel(self.params.beta)==17);
        end
        function output=predict(self,observation)
            x=double(extractdata(observation)); assert(isequal(size(x),[12 1]));
            p=self.params;
            lag=zeros(4,1);
            if p.history && ~isempty(self.previous)
                ix=p.history_indices_one_based;
                lag=x(ix)-self.previous(ix);
            end
            f=max(-4,min(4,([x;lag]-p.center(:))./p.scale(:)));
            increment=p.beta(1)+p.beta(2:end)'*f;
            baseline=double(extractdata(predict(self.base,observation)));
            y=max(-1,min(1,baseline+max(-p.step_limit,min(p.step_limit,increment))));
            self.previous=x;
            output=dlarray(single(y),'CB');
        end
    end
end
