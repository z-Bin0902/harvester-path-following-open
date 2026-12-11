function varargout=speed_branch_fit(op,varargin)
switch string(op)
 case "probes"
  q=varargin{1};speeds=varargin{2};remaining=varargin{3};
  o=shared_rl.speed_branch_sampling('probes',speeds,remaining);a=shared_rl.speed_branch_policy('evaluate',q,o);rows=struct([]);k=0;
  for v=speeds,for r=remaining,for len=1:11
   k=k+1;value=rad2deg(a.command(k));row=struct('speed',v,'remaining',r,'history_length',len, ...
    'step_deg',value,'passed',abs(value)<=.02,'structural_pass',abs(value)<=1e-6);
   rows=append(rows,row);
  end,end,end
  varargout={rows};
 case "gate"
  items=varargin{1};recovery=varargin{2};q=varargin{3};ref=varargin{4};p=varargin{5};fits=struct([]);late=struct([]);
  episodes=cellfun(@(t)t.episode_id,items(1:1800));
  for e=1:12
   [r,~]=shared_rl.speed_branch_action_fit('startup',items(find(episodes==ref.episodes(e))),q,"TRAIN",e,"GATE_400",p.acceptance);
   fits=append(fits,r);late=append(late,struct('initial_index',e,'rmse_deg',r.late_rmse_deg,'limit_deg',ref.late_limits(e),'passed',r.late_rmse_deg<=ref.late_limits(e)));
  end
  rows=struct([]);
  for k=1:2
   mask=(1:numel(items)>1800)&~recovery;label="NEW_TEACHER";if k==2,mask=recovery;label="RECOVERY";end
   rr=shared_rl.speed_branch_fit('phase',items(mask),q,label,"GATE_400",p);rows=[rows,rr];
  end
  protected=[ref.phase_limits.protected];assert(numel(rows)==numel(protected));
  oldItems=items(1:13137);oldRecovery=recovery(1:13137);oldPhase=struct([]);
  for k=1:2
   mask=(1:13137>1800)&~oldRecovery;label="NEW_TEACHER";if k==2,mask=oldRecovery;label="RECOVERY";end
   rr=shared_rl.speed_branch_fit('phase',oldItems(mask),q,label,"GATE_400",p);oldPhase=[oldPhase,rr];
  end
  high=oldPhase([oldPhase.speed]==2 & ismember(string({oldPhase.phase}),["ENTRY_EXIT","CONSTANT","REVERSAL","RECOVERY"]));
  assert(numel(high)==4);baseline=[ref.high_speed_reference.rmse_deg];values=[high.rmse_deg];
  ratio=mean(values.^2)/mean(baseline.^2);highPass=all(values<=baseline) && ratio<=p.high_speed_mse_factor;
  probes=shared_rl.speed_branch_fit('probes',q,p.train_probe_speeds,p.probe_remaining);
  varargout={struct('fits',fits,'late_rows',late,'phase_rows',rows,'protected_phase_mask',protected, ...
   'high_rows',high,'high_reference',ref.high_speed_reference,'high_mse_ratio',ratio,'high_passed',highPass, ...
   'fit_passed',sum([fits.passed]),'late_passed',sum([late.passed]),'protected_phase_passed',sum([rows(protected).passed]), ...
   'protected_phase_total',sum(protected),'probes',probes,'probe_passed',sum([probes.passed]), ...
   'passed',all([fits.passed]) && all([late.passed]) && all([rows(protected).passed]) && highPass && all([probes.passed]) && all([probes.structural_pass]))};
 case "phase"
  items=varargin{1};q=varargin{2};source=varargin{3};arm=varargin{4};p=varargin{5};rows=struct([]);
  speeds=round(cellfun(@(t)double(t.obs.history(11,end))*q.cfg.scale.vx,items),5);
  for v=unique(speeds)
   [r,~]=shared_rl.speed_branch_action_fit('phase',items(speeds==v),q,source,arm,p.acceptance);
   for k=1:numel(r),r(k).speed=v;end;rows=[rows,r]; %#ok<AGROW>
  end
  varargout={rows};
 otherwise,error('SharedRL:Operation','Unknown fit operation.');
end
end
function a=append(a,b),if isempty(a),a=b;else,a(end+1)=b;end,end
