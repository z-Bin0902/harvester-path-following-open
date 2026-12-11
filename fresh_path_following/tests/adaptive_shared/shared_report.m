function shared_report(root,out,experiment)
exe=getenv('HARVEST_PYTHON');if isempty(exe),exe='python3';end
if ispc
    quote=@(v) string([char(34) char(v) char(34)]);
else
    quote=@(v) string([char(39) strrep(char(v),char(39),char([39 34 39 34 39])) char(39)]);
end
script=fullfile(root,'tests','adaptive_shared','summarize_shared.py');
[code,log]=system(strjoin([quote(exe),quote(script),quote(out),string(experiment)]," "));
fprintf('%s',log);assert(code==0,'adaptive_shared:report','Results remain in the run directory. See the reporting error above.');
end
