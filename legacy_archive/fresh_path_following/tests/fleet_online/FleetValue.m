classdef FleetValue < handle
    properties
        weights=zeros(16,1); target=zeros(16,1); gram=zeros(16); rhs=zeros(16,1);
        ticks=0; rows=0; versions=0;
    end
    methods
        function commit(obj,F,Y)
            if isempty(Y),return;end
            n=numel(Y);obj.ticks=obj.ticks+1;obj.rows=obj.rows+n;
            obj.gram=.9985*obj.gram+(F*F')/n;
            obj.rhs=.9985*obj.rhs+(F*Y(:))/n;
            if mod(obj.ticks,10)~=0 || obj.ticks<20,return;end
            w=(obj.gram+2*eye(16))\obj.rhs;
            P=zeros(5);q=0;
            for i=1:5
                for j=i:5,q=q+1;P(i,j)=w(q);P(j,i)=w(q);end
            end
            [U,D]=eig(P,'vector');P=U*diag(min(30,max(0,D)))*U';q=0;
            for i=1:5
                for j=i:5,q=q+1;w(q)=P(i,j);end
            end
            w(16)=min(100,max(0,w(16)));obj.weights=w;obj.target=.85*obj.target+.15*w;obj.versions=obj.versions+1;
        end
        function v=pack(obj)
            for k=string(properties(obj))',v.(k)=obj.(k);end
        end
        function restore(obj,v)
            for k=string(fieldnames(v))',obj.(k)=v.(k);end
        end
    end
end
