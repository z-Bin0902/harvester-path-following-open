classdef Model < handle
    % Within-trip observations, stored in blocks. Never trained on a probe.
    properties
        prev=[]
        old=0
        signal=0
        innovation=0
        coef=zeros(19,5)
        local=eye(19)
        data=zeros(1024,25)
        cross=zeros(19,24)
        n=0
        mass=0
    end
    methods
        function observe(self,z,u,mid)
            if ~isempty(self.prev)
                dy=z-self.prev;self.n=self.n+1;
                % Estimate the drive deficit after allowing for acceleration.
                effort=mid-z(5)-.45*dy(4);
                self.innovation=effort-self.signal;
                self.signal=self.signal+.45*self.innovation;
                x=uncertainty_v7.features(self.prev,u,self.old,mid,self.prevMid);
                if self.n>size(self.data,1),self.data(end+1024,25)=0;end
                self.data(self.n,:)=[x',dy',self.signal];
                self.cross=self.cross+x*[x',dy'];
                if self.n>=20
                    reg=.002*diag([ones(1,5),5,ones(1,13)]);
                    whole=(self.cross(:,1:19)+reg)\self.cross(:,20:24);
                    m=self.data(1:self.n,:);
                    wt=exp(-.5*((m(:,25)-self.signal)/.03).^2);
                    T=m(:,1:19)'*(wt.*m(:,1:24));
                    self.local=T(:,1:19)+reg;
                    self.coef=self.local\(T(:,20:24)+reg*whole);
                    self.mass=sum(wt);
                end
            end
            self.prev=z;self.old=u;self.prevMid=mid;
        end
    end
    properties
        prevMid=2
    end
end
