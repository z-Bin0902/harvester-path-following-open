function result=speed_branch_sampling_audit(x,p,n)
%SPEED_BRANCH_SAMPLING_AUDIT Verify joint coverage before any optimizer update.
stream=RandStream('mt19937ar','Seed',p.sampling_seed);ids=zeros(n,128);hard=false(n,128);
for step=1:n
 [ids(step,:),hard(step,:)]=shared_rl.speed_branch_sampling('sample',x,stream,step,p);
 a=ids(step,:);old=a<=1800;tick=x.tick(a);rec=x.recovery(a);fresh=~old & ~rec;
 assert(isequal([sum(old & tick<10),sum(old & tick>=10 & tick<60),sum(old & tick>=60),sum(fresh),sum(rec)],[40,8,16,32,32]));
 for j=1:4,b=a((j-1)*10+(1:10));assert(isequal(x.tick(b),0:9) && numel(unique(x.episodes(b)))==1);end
 assert(sum(x.speed(a(fresh))==2)==16 && sum(x.speed(a(rec))==2)==16);
end
all=ids(:).';h=hard(:).';rows=struct([]);
for phase=["STRAIGHT","ENTRY_EXIT","CONSTANT","REVERSAL"]
 for v=[.8,1.25,2]
  stages="ALL";if phase=="STRAIGHT",stages=["STARTUP","STABLE"];end
  for stage=stages,for side=[-1,1]
   mask=all>1800 & ~x.recovery(all) & x.phase(all)==phase & x.speed(all)==v & x.side(all)==side;
   if stage=="STARTUP",mask=mask & x.tick(all)<10;elseif stage=="STABLE",mask=mask & x.tick(all)>=10;end
   uniform=sum(mask & ~h);difficult=sum(mask & h);assert(uniform>0 && uniform==difficult,'SharedRL:JointCoverage','Uniform/hard joint coverage missing.');
   row=struct('phase',phase,'speed',v,'stage',stage,'side',side,'uniform',uniform,'hard',difficult);rows=append(rows,row);
  end,end
 end
end
result=struct('steps',n,'rows',rows,'passed',true,'initial_uniform_counts',zeros(1,12));
for e=1:12
 mask=x.episode_index(ids(:,1:20))==e;result.initial_uniform_counts(e)=sum(mask,'all')/10;
 ticks=zeros(1,10);for j=1:10,ticks(j)=sum(all==x.first10(e,j));end
 assert(numel(unique(ticks))==1 && ticks(1)>0);
end
assert(max(result.initial_uniform_counts)-min(result.initial_uniform_counts)<=1);
end
function a=append(a,b),if isempty(a),a=b;else,a(end+1)=b;end,end
