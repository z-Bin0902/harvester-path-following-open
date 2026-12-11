classdef ReadoutBendLearner < BendLearner
    methods
        function self=ReadoutBendLearner(w,cfg,job,scene,segments,ts)
            self@BendLearner(w,cfg,job,scene,segments,ts);
        end
        function action=request(self,t,obs,s,ey,valid,alpha,prev,native)
            if self.lastGate>0
                % Read the learned policy on the same moving vehicle after the first exit window.
                self.mode="frozen";self.allowUpdate=false;
            end
            action=request@BendLearner(self,t,obs,s,ey,valid,alpha,prev,native);
        end
    end
end
