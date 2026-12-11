function varargout=retention_sampling(op,varargin)
%RETENTION_SAMPLING Real teacher replay and separate auxiliary tensors.
switch string(op)
 case "prepare"
  items=varargin{1};recovery=varargin{2};cfg=varargin{3};
  x=shared_rl.speed_curve_sampling('prepare',items,1800,recovery,cfg);
  old=1:numel(items)<=1800;new=~old & ~recovery;
  x.groups={find(old & x.tick<=2),find(old & x.tick>=3 & x.tick<=9), ...
   find(old & x.tick>=10 & x.tick<60),find(old & x.tick>=60), ...
   find(new & x.phase=="STRAIGHT"),find(new & x.phase=="ENTRY_EXIT"), ...
   find(new & x.phase=="CONSTANT"),find(new & x.phase=="REVERSAL"),find(recovery)};
  x.sequence_starts={[],[],[]};
  for k=1:numel(items)-9
   ts=items(k:k+9);ticks=cellfun(@(t)t.tick,ts);episodes=cellfun(@(t)t.episode_id,ts);
   if numel(unique(episodes))~=1 || any(diff(ticks)~=1),continue;end
   if any(cellfun(@(t)t.terminated || t.truncated,ts(1:9))),continue;end
   commands=cellfun(@(t)t.applied_command,ts(1:9));previous=cellfun(@(t)double(t.obs.previous),ts(2:10));
   assert(max(abs(commands-previous))<1e-6,'SharedRL:History','Consecutive teacher history mismatch.');
   kind=2;if all(old(k:k+9)),kind=1;elseif all(recovery(k:k+9)),kind=3;elseif ~all(new(k:k+9)),continue;end
   x.sequence_starts{kind}(end+1)=k;
  end
  assert(all(cellfun(@(a)~isempty(a),x.sequence_starts)));
  varargout={x};
 case "sample"
  x=varargin{1};stream=varargin{2};step=varargin{3};p=varargin{4};ids=[];
  for g=1:4,a=x.groups{g};ids=[ids,a(randi(stream,numel(a),1,p.old_quotas(g)))];end %#ok<AGROW>
  for g=5:8,ids=[ids,balanced(x.groups{g},4,x,stream,step,g)];end %#ok<AGROW>
  source=x.groups{9};prior=source(source<=13137);added=source(source>13137);
  if isempty(added),ids=[ids,balanced(prior,16,x,stream,step,9)];
  else,ids=[ids,balanced(prior,8,x,stream,step,9),balanced(added,8,x,stream,step,10)];end
  assert(numel(ids)==64);ids=ids(randperm(stream,64));seq=zeros(10,8);column=0;
  for g=1:3
   counts=[4,2,2];a=x.sequence_starts{g};
   for j=1:counts(g),column=column+1;start=a(randi(stream,numel(a)));seq(:,column)=start+(0:9).';end
  end
  varargout={ids,seq};
 case "observations"
  ts=varargin{1};h=cellfun(@(t)t.obs.history,ts,'UniformOutput',false);
  m=cellfun(@(t)t.obs.mask(:),ts,'UniformOutput',false);v=cellfun(@(t)t.obs.preview,ts,'UniformOutput',false);
  o=struct('history',cat(3,h{:}),'mask',cat(2,m{:}),'preview',cat(2,v{:}), ...
   'previous',single(cellfun(@(t)double(t.obs.previous),ts)));
  varargout={o};
 case "probes"
  speeds=varargin{1};remaining=varargin{2};o=struct('history',zeros(13,11,0,'single'), ...
   'mask',zeros(11,0,'single'),'preview',zeros(7,0,'single'),'previous',zeros(1,0,'single'));
  for v=speeds,for r=remaining
   f=zeros(13,1,'single');f(3)=1;f(4)=v/2;f(11)=v/2;f(13)=1;
   o.history(:,:,end+1)=repmat(f,1,11);o.mask(:,end+1)=1;o.preview(:,end+1)=single([zeros(6,1);r]);o.previous(end+1)=0;
  end,end
  varargout={o};
 otherwise,error('SharedRL:Operation','Unknown operation.');
end
end
function ids=balanced(source,n,x,stream,step,g)
vel=unique(x.speed(source));strata=cell(1,0);
for v=vel,for sg=[-1,1]
 a=source(abs(x.speed(source)-v)<1e-5 & x.side(source)==sg);if ~isempty(a),strata{end+1}=a;end %#ok<AGROW>
end,end
ids=zeros(1,n);
for j=1:n,slot=mod((step-1)*n+j+g-2,numel(strata))+1;a=strata{slot};ids(j)=a(randi(stream,numel(a)));end
end
