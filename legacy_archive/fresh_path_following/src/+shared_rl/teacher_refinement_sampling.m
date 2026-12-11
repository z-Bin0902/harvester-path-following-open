function varargout=teacher_refinement_sampling(op,varargin)
%TEACHER_REFINEMENT_SAMPLING Fixed time strata, unchanged causal records.
switch string(op)
    case "prepare"
        items=varargin{1}; cfg=varargin{2}; n=numel(items);
        assert(iscell(items) && any(n==[600,1800]),'SharedRL:TeacherPool','Only the fixed teacher pools are allowed.');
        names="teacher_"+(1:4);
        if n==1800, names=[names,"refine_teacher_"+(1:8)]; end
        ne=numel(names); episode=zeros(1,n); tick=zeros(1,n);
        for k=1:n
            t=shared_rl.replay("validate",items{k},cfg);
            e=find(string(t.episode_id)==names);
            assert(isscalar(e) && t.origin=="TRAIN_ROLLOUT" && t.mode=="FUSION" && t.alpha==0, ...
                'SharedRL:TeacherPool','Only declared TRAIN teacher episodes are permitted.');
            episode(k)=e; tick(k)=t.tick;
        end
        strata=ones(1,n); strata(tick>=1)=2; strata(tick>=3)=3;
        strata(tick>=10)=4; strata(tick>=60)=5;
        groups=cell(ne,5); counts=zeros(ne,5);
        for e=1:ne
            assert(isequal(sort(tick(episode==e)),0:149),'SharedRL:TeacherPool','Incomplete or duplicate teacher episode.');
            for g=1:5
                ids=find(episode==e & strata==g); [~,order]=sort(tick(ids));
                groups{e,g}=ids(order); counts(e,g)=numel(ids);
            end
        end
        assert(isequal(counts,repmat([1,2,7,50,90],ne,1)),'SharedRL:TeacherPool','Unexpected time strata.');
        varargout={struct('groups',{groups},'counts',counts,'episode',episode,'tick',tick, ...
            'stratum',strata,'count',n,'episodes',ne,'schema',"TEACHER_REFINEMENT_SAMPLING_V1")};
    case "sample"
        index=varargin{1}; stream=varargin{2}; step=varargin{3};
        assert(isa(stream,'RandStream') && index.schema=="TEACHER_REFINEMENT_SAMPLING_V1" && ...
            isscalar(step) && step==fix(step) && step>=1 && step<=600, ...
            'SharedRL:Sampling','An isolated stream and declared update number are required.');
        quota=[8,16,16,8,16]; ne=index.episodes; ids=zeros(1,64); offset=0;
        for g=1:5
            % Cyclic episode quotas are equal every batch (4 episodes), or
            % every three batches (12 episodes). No teacher history is edited.
            start=(step-1)*quota(g); assigned=mod(start+(0:quota(g)-1),ne)+1;
            for e=1:ne
                take=sum(assigned==e); if take==0, continue; end
                source=index.groups{e,g};
                if g==1
                    chosen=repmat(source,1,take);
                elseif g==2
                    preceding=floor(start/ne)+double(e<=mod(start,ne));
                    chosen=source(mod(preceding+(0:take-1),2)+1);
                else
                    chosen=source(randperm(stream,numel(source),take));
                end
                ids(offset+(1:take))=chosen; offset=offset+take;
            end
        end
        assert(offset==64,'SharedRL:Sampling','Batch quota mismatch.');
        varargout={ids(randperm(stream,64))};
    otherwise
        error('SharedRL:Sampling','Unknown refinement sampling operation.');
end
end
