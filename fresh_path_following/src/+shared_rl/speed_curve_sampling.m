function varargout=speed_curve_sampling(op,varargin)
%SPEED_CURVE_SAMPLING Fixed phase/speed quotas, actual teacher actions only.
switch string(op)
 case "classify"
  t=varargin{1};p=double(t.obs.preview(1:6));
  if max(abs(p))<1e-7,label="STRAIGHT";
  elseif min(p)<-1e-7 && max(p)>1e-7,label="REVERSAL";
  elseif max(p)-min(p)>1e-7,label="ENTRY_EXIT";
  else,label="CONSTANT";end
  varargout={label};
 case "prepare"
  items=varargin{1};oldCount=varargin{2};recovery=varargin{3};cfg=varargin{4};
  n=numel(items);phase=strings(1,n);tick=zeros(1,n);speed=tick;side=ones(1,n);
  for k=1:n
   shared_rl.replay('validate',items{k},cfg);assert(items{k}.alpha==0 && items{k}.mode=="FUSION",'SharedRL:TeacherLabel','Only executed teacher samples allowed.');
   phase(k)=shared_rl.speed_curve_sampling('classify',items{k});tick(k)=items{k}.tick;
   speed(k)=round(double(items{k}.obs.history(11,end))*cfg.scale.vx,5);
   preview=double(items{k}.obs.preview(1:6));first=find(abs(preview)>1e-7,1);
   if ~isempty(first),side(k)=sign(preview(first));
   elseif startsWith(items{k}.episode_id,"train_full_")
    number=str2double(extractAfter(items{k}.episode_id,"train_full_"));side(k)=1-2*mod(number+1,2);
   else,side(k)=sign(double(items{k}.obs.history(1,end)));if side(k)==0,side(k)=1;end
   end
  end
  assert(oldCount==1800 && numel(recovery)==n && ~any(recovery(1:oldCount)));
  old=1:n<=oldCount;new=~old & ~recovery;
  groups={find(old & tick<=2),find(old & tick>=3 & tick<=9),find(old & tick>=10 & tick<60),find(old & tick>=60), ...
   find(new & phase=="STRAIGHT" & tick<10),find(new & phase=="STRAIGHT" & tick>=10), ...
   find(new & phase=="ENTRY_EXIT"),find(new & phase=="CONSTANT"),find(new & phase=="REVERSAL"),find(recovery)};
  assert(all(cellfun(@(a)~isempty(a),groups)),'SharedRL:Coverage','A declared phase has no usable teacher samples.');
  for k=5:10,assert(all(ismember([.8,1.25,2],unique(speed(groups{k})))),'SharedRL:Coverage','Every new phase must cover all three speeds.');end
  for g=5:10,for v=[.8,1.25,2],for sg=[-1,1]
   assert(any(speed(groups{g})==v & side(groups{g})==sg),'SharedRL:Coverage','A speed/direction stratum is empty.');
  end,end,end
  varargout={struct('groups',{groups},'phase',phase,'tick',tick,'speed',speed,'side',side,'recovery',recovery,'count',n)};
 case "sample"
  x=varargin{1};arm=string(varargin{2});stream=varargin{3};step=varargin{4};
  assert(ismember(arm,["COVERAGE","RECOVERY"]) && step>=1 && step<=1800);
  ids=[];
  for g=1:4,source=x.groups{g};ids=[ids,source(randi(stream,numel(source),1,4))];end %#ok<AGROW>
  for g=5:8,ids=[ids,balanced(x.groups{g},8,x,stream,step,g)];end %#ok<AGROW>
  if arm=="COVERAGE",ids=[ids,balanced(x.groups{9},16,x,stream,step,9)];
  else,ids=[ids,balanced(x.groups{9},8,x,stream,step,9),balanced(x.groups{10},8,x,stream,step,10)];end
  assert(numel(ids)==64 && (arm=="RECOVERY" || ~any(x.recovery(ids))));
  varargout={ids(randperm(stream,64))};
 otherwise,error('SharedRL:Operation','Unknown sampling operation.');
end
end
function ids=balanced(source,n,x,stream,step,g)
ids=zeros(1,n);vel=[.8,1.25,2];
for j=1:n
 slot=mod((step-1)*n+j+g-2,6);v=vel(mod(slot,3)+1);sg=2*(slot>=3)-1;
 pool=source(abs(x.speed(source)-v)<1e-5 & x.side(source)==sg);
 ids(j)=pool(randi(stream,numel(pool)));
end
end
