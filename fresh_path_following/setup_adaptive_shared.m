function root=setup_adaptive_shared(cache)
% Set up the independent shared-controller study and compile its C++17 kernels.
root=fileparts(mfilename('fullpath'));
if nargin==0,cache=fullfile(tempdir,'harvester_adaptive_shared',computer('arch'));end
if ~isfolder(cache),mkdir(cache);end
for d=["src","tests/dualtrack","tests/dualtrack_value","tests/adaptive_shared"]
    addpath(fullfile(root,d));
end
sources=["src/+adaptive_shared/mhe_fast_solve.cpp","tests/dualtrack_value/value_plan.cpp", ...
    "src/+dualtrack/advance.cpp","src/+wheeled/wheel18.cpp","src/+adaptive_shared/value_forecast_plan.cpp"];
names=["mhe_fast_solve","dualtrack_value_plan","dualtrack_step","fleet_wheel_step","value_forecast_plan"];
for j=1:numel(names)
    source=fullfile(root,sources(j));target=fullfile(cache,names(j)+"."+mexext);stamp=target+".sha256";
    fid=fopen(source,'rb');assert(fid>=0);bytes=fread(fid,Inf,'*uint8');fclose(fid);
    md=java.security.MessageDigest.getInstance('SHA-256');md.update(typecast(bytes,'int8'));
    hash=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
    if isfile(target)&&isfile(stamp)&&strcmp(strtrim(fileread(stamp)),hash),continue;end
    temp=tempname(cache);mkdir(temp);clean=onCleanup(@()rmdir(temp,'s'));
    built=fullfile(temp,names(j)+"."+mexext);
    if ismac && strcmp(computer('arch'),'maca64') && isfile('/Library/Developer/CommandLineTools/usr/bin/clang++')
        script=fullfile(root,'tests','dualtrack_value','build_macos.sh');
        quote=@(v) string([char(39) strrep(char(v),char(39),char([39 34 39 34 39])) char(39)]);
        [status,log]=system(strjoin(["sh",quote(script),quote(matlabroot),quote(source),quote(built)]," "));
        assert(status==0,'%s',log);
    else
        if ispc,flags='COMPFLAGS=$COMPFLAGS /std:c++17';else,flags='CXXFLAGS=$CXXFLAGS -std=c++17 -O3';end
        mex('-R2018a',flags,'-outdir',temp,'-output',char(names(j)),char(source));
    end
    movefile(built,target,'f');writelines(string(hash),stamp);clear clean
end
addpath(cache,'-begin');
end
