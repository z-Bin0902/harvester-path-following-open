function setup_feedback(project,here)
% Build outside the repository. Each source revision uses a separate cache.
v2=fullfile(project,'experiments','counterfactual_v2');addpath(v2);setup_cf(project,v2);addpath(here,'-begin');
source=fullfile(here,'feedback_rollout.cpp');
md=java.security.MessageDigest.getInstance('SHA-256');
f=fopen(source,'rb');assert(f>=0);md.update(typecast(fread(f,Inf,'*uint8'),'int8'));fclose(f);
hash=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
cache=fullfile(tempdir,'harvester_feedback',computer('arch'),version('-release'),hash);
if ~isfolder(cache),mkdir(cache);end
target=fullfile(cache,['feedback_rollout.' mexext]);
if ~isfile(target)
    where=tempname(cache);mkdir(where);cleanup=onCleanup(@()rmdir(where,'s'));
    built=fullfile(where,['feedback_rollout.' mexext]);
    if ismac && strcmp(computer('arch'),'maca64') && isfile('/Library/Developer/CommandLineTools/usr/bin/clang++')
        quote=@(s) string([char(39) strrep(char(s),char(39),char([39 34 39 34 39])) char(39)]);
        [status,msg]=system(strjoin(["sh",quote(fullfile(project,'tests','dualtrack_value','build_macos.sh')), ...
            quote(matlabroot),quote(source),quote(built)],' '));assert(status==0,'%s',msg);
    else
        if ispc,flags='COMPFLAGS=$COMPFLAGS /std:c++17';else,flags='CXXFLAGS=$CXXFLAGS -std=c++17 -O3';end
        mex('-R2018a',flags,'-outdir',where,'-output','feedback_rollout',source);
    end
    movefile(built,target,'f');
end
addpath(cache,'-begin');
end
