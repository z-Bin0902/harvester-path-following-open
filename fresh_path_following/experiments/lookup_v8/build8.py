from data8 import *
def build():
    s=(V6/'+action_v6/geometry.m').read_text()
    s=once(s,'mode,offset,lambda)','mode,offset,lambda,shift)')
    s=once(s,'offset(:,:,1),lambda);','offset(:,:,1),lambda,[]);')
    s=once(s,'offset(:,:,2),lambda);','offset(:,:,2),lambda,shift);')
    s=once(s,'k,v,D,b,offset,lambda)','k,v,D,b,offset,lambda,shift)')
    s=once(s,'    old=U(t,:);',"""    if ~isempty(shift) && t<=5
        next=next+shift(:,:,t)'*[Z;U(t,:);old;one];
    end
    old=U(t,:);""")
    put('+lookup_v8/geometry.m',s)
    s=(U/'slip/+slip71/Policy.m').read_text()
    s=once(s,'        judge\n','        judge\n        stage1=nan(1,64)\n        lookup=nan(1,32)\n        variant8="rateSlip"\n')
    s=once(s,'[lambda,self.caution,self.evaluation]=slip71.evaluate(self.judge,self.rl,...\n                        self.memory,plan,last,a.v,self.mid,lambda,exposure,near,self.treatment);','''if any(self.variant8==["joint","rate"])
                        [lambda,self.caution,self.evaluation]=uncertainty_v7.evaluate(self.judge,self.rl,...
                            self.memory,plan,last,a.v,self.mid,lambda,exposure,near,self.treatment);
                    else
                        [lambda,self.caution,self.evaluation]=slip71.evaluate(self.judge,self.rl,...
                            self.memory,plan,last,a.v,self.mid,lambda,exposure,near,self.treatment);
                    end''')
    s=once(s,'self.speedTarget=ref;minimum=loss;','self.speedTarget=ref;minimum=loss;chosenV=vs;')
    s=once(s,'                self.extra(2)=self.speedTarget;', (H/'second.inc').read_text()+'                self.extra(2)=self.speedTarget;')
    put('+lookup_v8/Policy.m',s)
    s=(U/'slip/trial71.m').read_text().replace('trial71(','trial8(')
    s=s[:s.index('        if mode=="rateSlip"')]+'''        state.policy=lookup_v8.Policy(job.seed,variant);
        state.policy.method="bothFree_reserve";state.policy.variant8=mode;
        state.policy.treatment="rateSlip";
        if any(mode==["joint","rate"])
            state.policy.treatment=mode;state.policy.judge=uncertainty_v7.Model();
        end
'''+s[s.index('        state.policy.stopResponse'):]
    s=once(s,'path=struct(','''if job.mirror
    assert(cycling)
    road.samples(:,3:5)=-road.samples(:,3:5);
end
path=struct(''')
    s=once(s,'decision=nan(n,15);','decision=nan(n,15);stage1=nan(n,64);lookup8=nan(n,32);')
    s=once(s,'decision(tick,:)=state.policy.evaluation;','decision(tick,:)=state.policy.evaluation;\n        stage1(tick,:)=state.policy.stage1;lookup8(tick,:)=state.policy.lookup;')
    s=once(s,'decision=decision(1:tick,:);','decision=decision(1:tick,:);stage1=stage1(1:tick,:);lookup8=lookup8(1:tick,:);')
    s=once(s,"'decision','cuts'","'decision','stage1','lookup8','cuts'")
    put('trial8.m',s)
    s=(U/'slip/batch71.m').read_text().replace('71(','8(')
    s=once(s,"here,fullfile(here,'slip')","fullfile(root,'uncertainty_v7'),fullfile(root,'uncertainty_v7','slip'),here")
    s=once(s,"if strcmp(manifest,'repeat') && worker==1,exam8(project,here);end","if worker==1,exam8(project,here,manifest);end")
    s=once(s,"need=strcmp(manifest,'repeat')","need=ismember(string(manifest),[\"long\",\"mirror\",\"confirm\"])")
    put('batch8.m',s)
    s=(U/'slip/exam71.m').read_text().replace('exam71(project,here)','exam8(project,here,manifest)')
    s=s[:s.index('q=[')]+"""q=jsondecode(fileread(fullfile(here,[manifest '.json'])));
"""+s[s.index('root=fullfile'):];s=once(s,'    veh=dualtrack.vehicle','    if isfile(fullfile(root,string(route)+".mat")),continue;end\n    veh=dualtrack.vehicle')
    put('exam8.m',s)
def schedule(k,rs,seeds,patterns,modes,mir=False):
    q=[]
    for r in rs:
        for p in patterns:
            for seed in seeds:
                for m in modes:
                    t=task(k,r,seed,p,m)
                    if mir:t['scene']+='_mirror'
                    q.append(dict(t,rule='adaptive',mirror=mir))
    logjobs(k,q)
def develop():
    ms=['rateSlip','query','refine','both','center','local','partial']
    schedule('dev',[6180217,6583351],[1101181],['ABA','BAB','AAA','mix'],ms)
    schedule('cycles',[6737713,7115159],[1180109],['ABABABABABA','BABABABABAB'],ms)
if __name__=='__main__':build();develop()
