classdef DynamicAuthority < matlab.mixin.Copyable
    properties (SetAccess=private)
        alpha=0
        emaM=NaN
        emaR=NaN
        bandTime=0
        detail=zeros(1,6)
    end
    methods
        function alpha=step(self,n,sigma,epsM,epsR,kLead,e,valid)
            % Values compared here are forecasts made before either branch saw this observation.
            old=self.emaR;surprise=0;
            if isfinite(epsM)&&isfinite(epsR)
                if isfinite(old)
                    surprise=max(0,epsR/(old+.025)-3);
                    self.emaM=.75*self.emaM+.25*epsM;self.emaR=.75*old+.25*epsR;
                else
                    self.emaM=epsM;self.emaR=epsR;
                end
            end
            if abs(e)<=.05,self.bandTime=self.bandTime+.2;else,self.bandTime=0;end
            q=max(0,min(1,(n-20)/40));exc=q*sigma/(sigma+2e-4);
            adv=0;
            if isfinite(self.emaM)&&isfinite(self.emaR)
                logit=5*(self.emaM-self.emaR)/(.025+self.emaM+self.emaR)-3*surprise;
                adv=1/(1+exp(-max(-60,min(60,logit))));
            end
            phase=min(1,max(0,(kLead-.012)/(.08-.012)));
            floorWeight=.2*double(self.bandTime>=1);phase=floorWeight+(1-floorWeight)*phase;
            target=exc*adv*phase;
            if ~valid,target=0;end
            self.alpha=min(1,max(0,self.alpha+min(.15,max(-.15,target-self.alpha))));
            self.detail=[exc adv phase double(surprise>0) kLead target];
            alpha=self.alpha;
        end
    end
end
