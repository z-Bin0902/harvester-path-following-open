function t=observer_trace(action,row)
%OBSERVER_TRACE Audit-only log of committed observer updates in one scenario.
% Run observer_trace("reset") before each rollout; read using "get" afterwards.
persistent rows
if isempty(rows), rows=zeros(0,7); end
switch string(action)
    case "reset"
        rows=zeros(0,7);
    case "commit"
        assert(isnumeric(row) && numel(row)==7 && isfinite(row(1)));
        if ~isempty(rows) && rows(end,1)==row(1)
            rows(end,:)=row(:).';
        else
            assert(isempty(rows) || rows(end,1)<row(1),'Reset trace for a new rollout.');
            rows(end+1,:)=row(:).';
        end
    case "get"
        t=array2table(rows,'VariableNames',{'t_s','enabled','measured_vy_mps', ...
            'nominal_predicted_vy_mps','innovation_mps','estimated_step_bias_mps', ...
            'next_nominal_predicted_vy_mps'});
    otherwise
        error('Unknown observer trace action: %s',action);
end
end
