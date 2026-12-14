from data7 import *
def create():
    s=(V6/'speed/+speed_v6/Policy.m').read_text()
    s=once(s,'preference="base"','preference="base"\n        treatment="joint"\n        judge\n        evaluation=nan(1,15)')
    s=once(s,'self.mode=string(mode);','self.mode=string(mode);self.judge=uncertainty_v7.Model();')
    s=once(s,'[ur,rOK]=self.rl.propose(t);','''[ur,rOK]=self.rl.propose(t);
            self.judge.observe([a.z;a.v;mean(nav(7:8))],last,self.mid);''')
    i=s.index('                    [lambda,exposure,near]');j=s.index('                    self.refNom=',i)
    s=s[:i]+'''                    [lambda,exposure,near]=speed_v6.support(label,plan,last,self.rl,self.memory);
                    [lambda,self.caution,self.evaluation]=uncertainty_v7.evaluate(self.judge,self.rl,...
                        self.memory,plan,last,a.v,self.mid,lambda,exposure,near,self.treatment);
'''+s[j:]
    put('+uncertainty_v7/Policy.m',s)
    s=(V6/'speed/speed_trial.m').read_text().replace('speed_trial','trial7')
    i=s.index('        if ismember(mode,');j=s.index('        state.policy.stopResponse=',i)
    s=s[:i]+'''        state.policy=uncertainty_v7.Policy(job.seed,variant);
        state.policy.method="bothFree_reserve";state.policy.treatment=mode;
'''+s[j:]
    s=once(s,"if isa(state.policy,'speed_v6.Policy'),caution(tick)=state.policy.caution;end","caution(tick)=state.policy.caution;decision(tick,:)=state.policy.evaluation;")
    s=once(s,'caution=nan(n,1);','caution=nan(n,1);decision=nan(n,15);')
    s=once(s,'caution=caution(1:tick);','caution=caution(1:tick);decision=decision(1:tick,:);')
    s=once(s,"'caution','supportLog'","'caution','supportLog','decision'")
    put('trial7.m',s)
def schedule(name,routes,seeds,cases):
    rows=[]
    for r in routes:
        for p,modes in cases.items():
            for seed in seeds:
                for mode in modes:
                    j=task(name,r,seed,p,mode);j['rule']='adaptive'
                    rows.append(j)
    logjobs(name,rows)
if __name__=='__main__':
    create()
    schedule('dev',[4001737,4179529,4337581,4497157],[813137],dict.fromkeys(['ABA','BAB','AAA','ACA','mix'],['joint','rate','blend','full','jointMove','jointRisk','rateCost','rateMove','rateWatch']))
