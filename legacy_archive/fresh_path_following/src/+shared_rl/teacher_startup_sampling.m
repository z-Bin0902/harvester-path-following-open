function varargout=teacher_startup_sampling(op,varargin)
%TEACHER_STARTUP_SAMPLING Fixed 900-update sampling; immutable TRAIN records.
switch string(op)
    case "prepare"
        assert(numel(varargin{1})==1800,'SharedRL:TeacherPool','Exactly the sealed 1800 records are required.');
        varargout={shared_rl.teacher_refinement_sampling("prepare",varargin{:})};
    case "sample"
        ix=varargin{1}; strategy=string(varargin{2}); stream=varargin{3}; step=varargin{4};
        assert(isa(stream,'RandStream') && ix.count==1800 && ix.episodes==12 && ...
            isscalar(step) && step==fix(step) && step>=1 && step<=900, ...
            'SharedRL:Sampling','Fixed pool, isolated stream and approved step required.');
        if strategy=="CURRENT"
            % 600 is a multiple of the old three-batch allocation cycle.
            ids=shared_rl.teacher_refinement_sampling("sample",ix,stream,mod(step-1,600)+1);
        elseif strategy=="FIRST_THREE"
            ids=zeros(1,64); offset=0;
            for e=1:12
                chosen=[ix.groups{e,1},ix.groups{e,2}];
                ids(offset+(1:3))=chosen; offset=offset+3;
            end
            for g=[3,4,5]
                episodes=1:12;
                if g==4, episodes=mod((step-1)*4+(0:3),12)+1; end
                for e=episodes
                    source=ix.groups{e,g}; offset=offset+1;
                    ids(offset)=source(randperm(stream,numel(source),1));
                end
            end
            assert(offset==64,'SharedRL:Sampling','Incorrect batch quota.');
            ids=ids(randperm(stream,64));
        else
            error('SharedRL:Sampling','Unknown startup sampling strategy.');
        end
        varargout={ids};
    otherwise
        error('SharedRL:Sampling','Unknown startup sampling operation.');
end
end
