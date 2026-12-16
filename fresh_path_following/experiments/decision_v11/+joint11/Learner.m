classdef Learner < joint11.Core
    % Causal response learning. The only observations are measured nav and
    % previously delivered commands. No field, payload, event or gate input.
    properties
        rule
        G=zeros(6); B=zeros(6,3); Gf=zeros(6); Bf=zeros(6,3)
        bank=zeros(6,3); offset=zeros(6,3)
        Gfx=zeros(6,12)
        holdBank=false; holdFast=false; holdAll=false
        Gc=zeros(12); Bc=zeros(12,3); C=zeros(12,3); context=0
        fits=0
    end
    methods
        function self=Learner(seed,path,rule)
            self@joint11.Core("dualtrack",seed,path);
            self.rule=string(rule);
        end
        function a=observe(self,nav,last)
            z0=self.previousState;old=self.olderD;prev=self.model;
            a=observe@joint11.Core(self,nav,last);
            s=mean(nav(7:8))-nav(4);c=tanh(s/.25);
            if isempty(z0),self.context=c;return;end
            x=[z0;last;old;1];y=(a.z-z0)';n=self.transitions;
            if ~self.learning
                % Parameter freeze. State estimates and queries of the stored response still move.
                self.context=c;self.bank=self.C(1:6,:)+c*self.C(7:12,:);
                self.model=self.bank+self.offset;return
            end
            if self.holdAll,self.model=prev;return;end
            rule0=self.rule;
            if rule0=="step"
                if n>=10
                    self.model=self.modelGram\self.modelRhs;self.bank=self.model;self.fits=self.fits+1;
                end
                return
            end
            readonly=rule0=="read" && n>300;
            if rule0=="read",rule0="anchor";end
            lock=self.holdBank || (rule0=="anchor" && n>300);
            factor=1;
            if rule0=="short",factor=.989;end
            f=[x;x*self.context];self.context=c;
            self.G=self.G+x*x';self.B=self.B+x*y;
            if ~lock
                self.Gc=factor*self.Gc+f*f';self.Bc=factor*self.Bc+f*y;
            end
            self.Gfx=.90*self.Gfx+x*f';
            self.Gf=.90*self.Gf+x*x';self.Bf=.90*self.Bf+x*y;
            if mod(n,10)==0 && ~lock
                self.C=(self.Gc+blkdiag(self.firstGram,diag([.05 .05 .05 .05 .05 .5])))\self.Bc;
                self.bank=(self.G+self.firstGram)\self.B;
            end
            if ismember(rule0,["context","adaptive","aligned","anchor","short"])
                self.bank=self.C(1:6,:)+c*self.C(7:12,:);
            end
            if rule0=="v4",return;end
            D=diag([.10 .10 .10 .10 .10 5]);
            if self.holdFast || readonly
                self.offset=zeros(6,3);
            elseif rule0=="aligned"
                self.offset=(self.Gf+D)\(self.Bf-self.Gfx*self.C);
                self.fits=self.fits+1;
            elseif ismember(rule0,["dual","adaptive","batch","anchor","short"])
                if rule0~="batch" || mod(n,10)==0
                    self.offset=(self.Gf+D)\(self.Bf-self.Gf*self.bank);
                    self.fits=self.fits+1;
                end
            elseif rule0~="context" && rule0~="long"
                error('Unknown rule %s',rule0)
            end
            if n>=10,self.model=self.bank+self.offset;end
        end
    end
end
