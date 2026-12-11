classdef FleetAgent < ValueTrack
    properties
        episodeBase=0; row=[]; label=[];
    end
    methods
        function obj=FleetAgent(seed,ref)
            obj@ValueTrack("critic",seed,ref,struct('gain',1,'margin',0));
        end
        function [td,y]=updateValue(obj,nextFeature,cost)
            i=obj.transitions; n=12; g=.985;
            obj.row=[];obj.label=[];obj.costRing(mod(i-1,n)+1)=cost;td=NaN;y=NaN;
            if i-obj.episodeBase<n,return;end
            start=i-n;f=obj.featureRing(:,mod(start,n)+1);
            y=(g.^(0:n-1))*obj.costRing(mod(start:start+n-1,n)+1)+g^n*obj.target'*nextFeature;
            td=y-obj.weights'*f;obj.row=f;obj.label=y;
        end
        function sync(obj,head)
            obj.weights=head.weights;obj.target=head.target;obj.valueVersion=head.versions;obj.valueSamples=head.rows;
        end
        function d=pack(obj)
            names=["modelGram","modelRhs","model","modelVersion","transitions"];
            for k=names,d.(k)=obj.(k);end
        end
        function restore(obj,d)
            for k=string(fieldnames(d))',obj.(k)=d.(k);end
            obj.episodeBase=obj.transitions;
        end
    end
end
