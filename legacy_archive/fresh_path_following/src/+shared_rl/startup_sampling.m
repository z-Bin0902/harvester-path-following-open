function varargout = startup_sampling(op,varargin)
%STARTUP_SAMPLING Original 600 TRAIN teacher records; no observation rewriting.
switch string(op)
    case "prepare"
        items=varargin{1}; cfg=varargin{2};
        assert(iscell(items) && numel(items)==600,'SharedRL:TeacherPool','Exactly 600 original samples required.');
        episode=zeros(1,600); tick=zeros(1,600);
        for k=1:600
            t=shared_rl.replay("validate",items{k},cfg);
            episode(k)=findEpisode(t.episode_id);
            assert(t.origin=="TRAIN_ROLLOUT" && t.mode=="FUSION" && t.alpha==0, ...
                'SharedRL:TeacherPool','Only original TRAIN teacher behavior is permitted.');
            tick(k)=t.tick;
        end
        strata=ones(1,600); strata(tick>=1)=2; strata(tick>=10)=3; strata(tick>=60)=4;
        groups=cell(4,4); counts=zeros(4,4);
        for e=1:4
            assert(isequal(sort(tick(episode==e)),0:149),'SharedRL:TeacherPool','Incomplete or duplicate teacher episode.');
            for g=1:4
                groups{e,g}=find(episode==e & strata==g); counts(e,g)=numel(groups{e,g});
            end
        end
        assert(isequal(counts,repmat([1,9,50,90],4,1)),'SharedRL:TeacherPool','Unexpected temporal strata.');
        varargout={struct('groups',{groups},'counts',counts,'episode',episode,'tick',tick, ...
            'stratum',strata,'count',600,'schema',"STARTUP_SAMPLING_V1")};
    case "sample"
        index=varargin{1}; arm=string(varargin{2}); stream=varargin{3};
        assert(isa(stream,'RandStream') && index.schema=="STARTUP_SAMPLING_V1", ...
            'SharedRL:Sampling','Explicit isolated sampling stream required.');
        if arm=="UNIFORM"
            ids=randperm(stream,index.count,64);
        elseif arm=="BALANCED"
            ids=zeros(1,64); offset=0;
            for g=1:4
                for e=1:4
                    source=index.groups{e,g};
                    if g==1, chosen=repmat(source,1,4);
                    else, chosen=source(randperm(stream,numel(source),4)); end
                    ids(offset+(1:4))=chosen; offset=offset+4;
                end
            end
            ids=ids(randperm(stream,64));
        else
            error('SharedRL:Sampling','Unknown sampling arm.');
        end
        varargout={ids};
    otherwise
        error('SharedRL:Sampling','Unknown sampling operation.');
end
end
function e=findEpisode(id)
e=find(string(id)==("teacher_"+(1:4)));
assert(isscalar(e),'SharedRL:TeacherPool','New trajectories may not enter the repair sampler.');
end
