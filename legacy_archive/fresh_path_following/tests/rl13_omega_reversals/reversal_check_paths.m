function reversal_check_paths(root,out,protocolHash)
addpath(root,fullfile(root,'src'));
cases=jsondecode(fileread(fullfile(out,'geometry_cases.json')));
cfg=reference_config();assert(cfg.radiusMin==5.2 && cfg.radiusMax==5.8);
for i=1:numel(cases)
    c=cases(i);
    opt=struct('radius',c.R_m,'length',c.row_m,'rowSpacing',c.spacing_m,'transitionLength',c.transition_m);
    path=reference_path_library('compound_omega',opt);sg=path.segments;
    assert(path.nSegments==17 && isequal(find([sg.kappa0].*[sg.kappa1]<-1e-12),[4,6,12,14]));
    assert(abs(path.samples.X(end)-c.row_m)<1e-7 && abs(path.samples.Y(end)-2*c.spacing_m)<1e-7);
end
answer=struct('count',numel(cases),'protocol_sha256',protocolHash,'radius_range_m',[cfg.radiusMin cfg.radiusMax]);
target=fullfile(out,'native_geometry.json');tmp=[target '.tmp'];fid=fopen(tmp,'w');assert(fid>=0);
fwrite(fid,jsonencode(answer));fclose(fid);movefile(tmp,target,'f');
fprintf('Verified all %d double-Omega geometries with the native constructor.\n',numel(cases));
end
