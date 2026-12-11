function export_mhe_repair_evidence(root)
% Read completed results only. No MHE solve, rollout, or learning calls.
out=fullfile(root,'results','mhe_input_prior_repair_20261021');
assert(isfile(fullfile(out,'execution_report.json')));
summary=readtable(fullfile(out,'comparison_summary.csv'),'TextType','string');
weak=table();process=table();physical=table();segments=table();
for n=1:height(summary)
    row=summary(n,:);v=row.variant;k=row.kind;id=row.sequence;
    q=load(fullfile(out,sprintf('%s_%s_%02d.mat',k,v,id)),'result','s');r=q.result;s=q.s;ix=s.indices;
    mask=ix;if k=="synthetic",mask=ix(s.t(ix)>=15);end
    W=r.weak_direction(:,ix);[~,largest]=max(abs(W),[],1);
    signValue=sign(W(sub2ind(size(W),largest,1:numel(ix))));signValue(signValue==0)=1;W=W.*signValue;
    weak=[weak;table(repmat(v,numel(ix),1),repmat(k,numel(ix),1),repmat(id,numel(ix),1),s.t(ix), ...
        r.raw_singular(4,ix).',r.projected_singular(4,ix).',r.regularized_singular(4,ix).',r.information_fraction(ix).', ...
        W(1,:).',W(2,:).',W(3,:).',W(4,:).', ...
        'VariableNames',{'variant','kind','sequence','time_s','raw_sigma_min','projected_sigma_min','regularized_sigma_min','retained_information_fraction','weak_rho1','weak_rho2','weak_rho3','weak_rho4'})]; %#ok<AGROW>
    wRms=sqrt(mean(r.w(:,mask).^2,2));
    process=[process;table(v,k,id,s.speed,wRms(1),wRms(2),mean(r.cost_parts(2,mask)),mean(r.cost_parts(3,mask)), ...
        median(r.regularized_singular(4,mask)), 'VariableNames',{'variant','kind','sequence','speed_mps','w_vy_rms_mps2','w_r_rms_radps2','measurement_cost_mean','process_cost_mean','regularized_sigma_min_median'})]; %#ok<AGROW>
    if k=="vehicle"
        theta0=s.cfg.theta0;thetaRef=theta0+abs(theta0).*s.referenceRho(:,mask);
        thetaEst=theta0+abs(theta0).*r.rho(:,mask);
        for a=0:4
            idx=a;if a==0,idx=1:4;end
            p=table(v,id,s.speed,a,sqrt(mean(s.referenceRho(idx,mask).^2,'all')), ...
                sqrt(mean(((thetaEst(idx,:)-thetaRef(idx,:))./abs(thetaRef(idx,:))).^2,'all')), ...
                sqrt(mean(((theta0(idx)-thetaRef(idx,:))./abs(thetaRef(idx,:))).^2,'all')), ...
                'VariableNames',{'variant','sequence','speed_mps','component_zero_is_all','nominal_rho_reference_rmse','estimated_physical_reference_relative_rmse','nominal_physical_reference_relative_rmse'});
            physical=[physical;p]; %#ok<AGROW>
        end
        if v=="original"
            segments=[segments;table(id,s.speed,min(s.U(3,ix)),max(s.U(3,ix)),min(s.U(1,ix)),max(s.U(1,ix)), ...
                'VariableNames',{'sequence','speed_mps','curvature_min_per_m','curvature_max_per_m','steering_min_rad','steering_max_rad'})]; %#ok<AGROW>
        end
    end
end
writetable(weak,fullfile(out,'weak_directions.csv'));writetable(process,fullfile(out,'process_information_summary.csv'));
writetable(physical,fullfile(out,'physical_reference_comparison.csv'));writetable(segments,fullfile(out,'selected_segment_geometry.csv'));
fid=fopen(fullfile(out,'postprocess_report.json'),'w');c=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',jsonencode(struct('cases',height(summary),'weak_direction_rows',height(weak),'optimization_calls',0,'vehicle_trajectories',0,'training_updates',0),PrettyPrint=true));
end
