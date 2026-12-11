function stage1b_export_series(root,res,out)
%STAGE1B_EXPORT_SERIES Export R2 and matching unified A/D series to CSV (analysis only).
% No simulation. Measured e_y/e_psi come from the controller diagnostic
% (ideal synchronous sensor); D_PRIME adds its actuator-estimate log.
root=char(root); res=char(res); out=char(out);
file=fullfile(out,'r2_series.csv'); assert(~isfile(file),'Refusing to overwrite %s.',file);
fid=fopen(file,'w'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,'scene,arm,t_s,ey_m,epsi_rad,kappa_1pm,u_rad,delta_rad,act_valid,act_wn,act_zeta,act_offset_deg,act_updates\n');
unifiedA=containers.Map({3,4,6,12},{11,15,23,48}); unifiedD=containers.Map({3,4,6,12},{12,16,24,49});
for scene=[3 4 6 12]
    items={"A",fullfile(root,'results','unified_four_algorithm_20261023',sprintf('case_%03d',unifiedA(scene)),'run.mat'); ...
           "D",fullfile(root,'results','unified_four_algorithm_20261023',sprintf('case_%03d',unifiedD(scene)),'run.mat')};
    for arm=["A_PRIME","D_F","D_PRIME"]
        items(end+1,:)={arm,fullfile(res,sprintf('r2_%s_s%02d',lower(arm),scene),'run.mat')}; %#ok<AGROW>
    end
    if scene==6, items(end+1,:)={"A_PRIME0",fullfile(res,'r2_a_prime0_s06','run.mat')}; end
    for i=1:size(items,1)
        z=load(items{i,2},'r'); r=z.r;
        if isempty(r), fprintf('missing %s\n',items{i,2}); continue; end
        c=r.logs.controller.values; s=r.logs.sensor.values; u=r.logs.applied.values(:,1);
        act=nan(size(c,1),5);
        if isfield(r.logs,'mhe') && isfield(r.logs.mhe,'actuator')
            e=r.logs.mhe.actuator.named; act=[e.valid,e.wn,e.zeta,rad2deg(e.offset),e.updates];
        end
        for k=1:size(c,1)
            fprintf(fid,'%d,%s,%.3f,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n',scene, ...
                items{i,1},r.logs.controller.t(k),c(k,1),c(k,2),c(k,4),u(k),s(k,8),act(k,:));
        end
    end
end
fprintf('SERIES written %s\n',file);
end
