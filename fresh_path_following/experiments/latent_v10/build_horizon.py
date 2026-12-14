from data10 import *
def build():
    s=(H/'+observer10/update.m').read_text()
    s=s.replace('tag=ctrl.variant9;', '''tag=ctrl.variant9;
N=5;
if any(tag==["deep","lateral","deepTwice","fixed10","flat10","stop10"]),N=10;end
if tag=="eight",N=8;end
if tag=="wide",N=16;end
if tag=="shorter",N=3;end
runN=max(5,N);
''').replace('if tag=="simple"','if any(tag==["simple","fixed10"])').replace('if tag=="blank"','if any(tag==["blank","flat10"])').replace('if tag~="static"','if ~any(tag==["static","stop10"])')
    s=once(s,'lev=zeros(1,5)','lev=zeros(1,runN)')
    s=once(s,'zeros(3,17,5)','zeros(3,17,runN)')
    s=once(s,'E=eye(5);D=zeros(5,5);Du=zeros(1,5);Dg=zeros(ng,5);','E=eye(runN);D=zeros(5,runN);Du=zeros(1,runN);Dg=zeros(ng,runN);')
    s=once(s,'for k=1:5','for k=1:runN')
    s=once(s,'zeros(1,5);ds','zeros(1,runN);ds')
    s=once(s,'shift.map(:,1:6,k)','shift.map(:,1:runN+1,k)').replace('DN(1:3,:)*plan(1:5)','DN(1:3,:)*plan(1:runN)')
    s=once(s,'    effect=B','    if k==5,dist5=dist;end\n    effect=B')
    s=once(s,'d=dist(2)-dist(1);',"""shift.map=shift.map(:,:,1:N);shift.lev=lev;shift.dyn=dbg;
dbg=dbg(1:35);dist=dist5;ctx=ctx(1:5);M=M(1:5);S=S(1:5);lev=lev(1:5);
d=dist(2)-dist(1);""")
    s=once(s,'record=[ctx,M,V,S,','record=[ctx,M,V(1:5),S,')
    put('+horizon10/update.m',s)
    s=(H/'+latent10/geometry.m').read_text()
    put('+horizon10/geometry.m',once(s,'&& t<=5','&& t<=size(shift.map,3)'))
    s=(H/'+observer10/Policy.m').read_text().replace('observer10.update','horizon10.update').replace('latent10.geometry','horizon10.geometry')
    s=once(s,'latent=nan(1,35)','latent=nan(1,35)\n        extended=nan(1,208)')
    s=once(s,'baseV=chosenV(1:5);','baseV=chosenV(1:5);allV=chosenV;')
    s=once(s,'"repeatObs","coupledTwice"','"repeatObs","coupledTwice","deepTwice"')
    s=once(s,"                    h=self.lookup(21:25)';",'''                    if isstruct(shift)
                        m=numel(velocity);r=1:m;
                        if self.variant9~="lateral"
                            chosenV(r)=max(.3,min(3.4,allV(r)+(velocity(:)-allV(r))./(1+shift.lev')));
                        end
                        self.extended(1:16)=allV;self.extended(17:32)=chosenV;
                        self.extended(33:48)=firstPlan(:,2);self.extended(49:48+m)=shift.lev;
                        self.extended(65:64+7*m)=shift.dyn;
                        self.extended(177:176+m)=velocity;
                        self.extended(193:208)=firstPlan(:,1);
                    end
                    h=self.lookup(21:25)';''')
    s=once(s,'velocity(:)-baseV','reshape(velocity(1:5),[],1)-baseV')
    put('+horizon10/Policy.m',s)
    s=(H/'trialobs.m').read_text().replace('trialobs(','trialwide(').replace('observer10.Policy','horizon10.Policy')
    s=s.replace('latent=nan(n,35);','extended=nan(n,208);latent=nan(n,35);').replace('latent(tick,:)=','extended(tick,:)=state.policy.extended;latent(tick,:)=')
    s=s.replace('latent=latent(1:tick,:);','extended=extended(1:tick,:);latent=latent(1:tick,:);').replace("'trajectory.mat'),'latent',","'trajectory.mat'),'extended','latent',")
    put('trialwide.m',s)
    s=(H/'batchobs.m').read_text().replace('batchobs(','batchwide(').replace('trialobs(','trialwide(')
    put('batchwide.m',s)
    qs=[]
    for q in jobs('dev'):
        if q['mode']=='drive':
            for m in ['deep','wide','lateral','fixed10','deepTwice','eight']:qs.append(dict(q,cohort='span',mode=m))
    writejobs('span',qs)
if __name__=='__main__':build()
