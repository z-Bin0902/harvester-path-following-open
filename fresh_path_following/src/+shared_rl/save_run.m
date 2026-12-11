function varargout = save_run(op,varargin)
%SAVE_RUN Ownership-checked artifacts. No default checkpoint replacement.
switch string(op)
    case "create"
        root=varargin{1};
        if ~isfolder(root), mkdir(root); end
        directory=fullfile(root,char("check_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
        [~,lease]=pfcs_result_lifecycle("create",root,directory,varargin{2});
        varargout={struct('root',root,'directory',directory,'lease',lease)};
    case "path"
        a=varargin{1}; target=fullfile(a.directory,varargin{2});
        pfcs_result_lifecycle("assert_writable",a.root,a.directory,a.lease,target);
        assert(~isfile(target) && ~isfolder(target),'SharedRL:Overwrite','Refuse artifact overwrite.');
        varargout={target};
    case "mat"
        a=varargin{1}; name=varargin{2}; data=varargin{3};
        target=shared_rl.save_run("path",a,name); save(target,'-struct','data');
    case "text"
        target=shared_rl.save_run("path",varargin{1},varargin{2});
        fid=fopen(target,'w','n','UTF-8'); assert(fid>=0,'SharedRL:Write','Cannot create artifact.');
        cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
        fprintf(fid,'%s',varargin{3});
    case "seal"
        a=varargin{1}; pfcs_result_lifecycle("seal",a.root,a.directory,a.lease);
        info=pfcs_result_lifecycle("inspect",a.root,a.directory);
        assert(info.state=="SEALED" && info.manifest_verified && ~info.writer_lock_present, ...
            'SharedRL:Seal','Sealed artifact integrity failed.'); varargout={info};
    case "release"
        a=varargin{1}; pfcs_result_lifecycle("release",a.root,a.directory,a.lease);
    case "hash"
        fid=fopen(varargin{1},'rb'); assert(fid>=0,'SharedRL:Read','Cannot read source.');
        cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
        md=java.security.MessageDigest.getInstance('SHA-256');
        while ~feof(fid), md.update(typecast(fread(fid,1048576,'*uint8'),'int8')); end
        varargout={string(lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])))};
    otherwise
        error('SharedRL:ArtifactOperation','Unknown artifact operation.');
end
end
