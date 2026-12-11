function stage1_r1_series(out)
%STAGE1_R1_SERIES Export the saved R1 controller series to CSV (analysis only).
% Reads r1_*/run.mat; no simulation. Columns: arm, t, measured e_y and e_psi
% (ideal synchronous sensor), reference curvature, applied command, measured
% steering angle; D_PRIME adds the identified wn/zeta/offset when logged.
out=char(out); arms=["a","d","a_prime","d_prime"];
file=fullfile(out,'r1_series.csv'); assert(~isfile(file),'Refusing to overwrite %s.',file);
fid=fopen(file,'w'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,'arm,t_s,ey_m,epsi_rad,kappa_1pm,u_rad,delta_rad,act_valid,act_wn,act_zeta,act_offset_rad\n');
for a=arms
    z=load(fullfile(out,char("r1_"+a),'run.mat'),'r'); r=z.r;
    c=r.logs.controller.values; s=r.logs.sensor.values; u=r.logs.applied.values(:,1);
    act=nan(size(c,1),4);
    if isfield(r.logs,'mhe') && isfield(r.logs.mhe,'actuator')
        e=r.logs.mhe.actuator.named; act=[e.valid,e.wn,e.zeta,e.offset];
    end
    for k=1:size(c,1)
        fprintf(fid,'%s,%.3f,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n',a, ...
            r.logs.controller.t(k),c(k,1),c(k,2),c(k,4),u(k),s(k,8),act(k,:));
    end
end
fprintf('SERIES written %s\n',file);
end
