function varargout=equilibrium_fit(op,varargin)
switch string(op)
 case "probes"
  q=varargin{1};speeds=varargin{2};remaining=varargin{3};
  o=shared_rl.equilibrium_sampling('probes',speeds,remaining);a=shared_rl.equilibrium_policy('evaluate',q,o);rows=struct([]);k=0;
  for v=speeds,for r=remaining,for len=1:11
   k=k+1;value=rad2deg(a.command(k));row=struct('speed',v,'remaining',r,'history_length',len, ...
    'step_deg',value,'passed',abs(value)<=.02,'structural_pass',abs(value)<=1e-6);
   rows=append(rows,row);
  end,end,end
  varargout={rows};
 case "anchor"
  items=varargin{1};q=varargin{2};p=varargin{3};
  mask=false(1,1800);bound=zeros(1,1800,'single');rows=struct([]);
  episodes=cellfun(@(t)t.episode_id,items);ep=unique(episodes,'stable');
  for e=1:12
   ids=find(episodes==ep(e));[r,d]=shared_rl.equilibrium_action_fit('startup',items(ids),q,"TRAIN",e,"SOURCE_4500",p.acceptance);
   rows=append(rows,r);tick=d.tick;eligible=false(size(tick));limit=.20*ones(size(tick));
   eligible(tick<=2)=r.first_passed && r.first_three_passed;limit(tick<=2)=.32;
   eligible(tick>=3 & tick<10)=r.early_passed;
   mid=tick>=10 & tick<60;eligible(mid)=sqrt(mean(d.error_deg(mid).^2))<=.20;
   eligible(tick>=60)=r.late_passed;limit(tick>=60)=min(.04,1.10*r.late_rmse_deg);
   mask(ids)=eligible;bound(ids)=single(deg2rad(limit)/q.cfg.step);
  end
  varargout={struct('mask',mask,'bound',bound,'rows',rows,'episodes',ep)};
 case "gate"
  items=varargin{1};q=varargin{2};anchor=varargin{3};p=varargin{4};rows=struct([]);fits=struct([]);
  episodes=cellfun(@(t)t.episode_id,items);
  for e=1:12
   [a,~]=shared_rl.equilibrium_action_fit('startup',items(episodes==anchor.episodes(e)),q,"TRAIN",e,"GATE_400",p.acceptance);
   fits=append(fits,a);limit=min(.04,1.10*anchor.rows(e).late_rmse_deg);
   rows=append(rows,struct('initial_index',e,'late_rmse_deg',a.late_rmse_deg,'limit_deg',limit,'passed',a.late_rmse_deg<=limit));
  end
  probes=shared_rl.equilibrium_fit('probes',q,p.train_probe_speeds,p.probe_remaining);
  varargout={struct('fits',fits,'late_rows',rows,'probes',probes,'fit_passed',sum([fits.passed]), ...
   'late_passed',sum([rows.passed]),'probe_passed',sum([probes.passed]), ...
   'passed',all([fits.passed]) && all([rows.passed]) && all([probes.passed]) && all([probes.structural_pass]))};
 case "phase"
  items=varargin{1};q=varargin{2};source=varargin{3};arm=varargin{4};p=varargin{5};rows=struct([]);
  speeds=round(cellfun(@(t)double(t.obs.history(11,end))*q.cfg.scale.vx,items),5);
  for v=unique(speeds)
   [r,~]=shared_rl.equilibrium_action_fit('phase',items(speeds==v),q,source,arm,p.acceptance);
   for k=1:numel(r),r(k).speed=v;end;rows=[rows,r]; %#ok<AGROW>
  end
  varargout={rows};
 otherwise,error('SharedRL:Operation','Unknown fit operation.');
end
end
function a=append(a,b),if isempty(a),a=b;else,a(end+1)=b;end,end
