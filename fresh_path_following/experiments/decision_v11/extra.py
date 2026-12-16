"""Secondary mechanism study, declared separately after initial partial scoring."""
from design import root as H,design,np,json
base=H/'sensitivity';target=base/'+joint11';target.mkdir(parents=True,exist_ok=True)
src=H/'+joint11'
def change(t,a,b):
    assert t.count(a)==1
    return t.replace(a,b)
p=change((src/'Policy.m').read_text(),'if self.mode=="cruise",refs=2;self.resources(6)=0;end',
    'if self.mode=="servo",refs=2;end')
p=change(p,'[cmd,id,~,log,preview,cost,margin]','[cmd,id,~,log,preview,cost,margin,expected]')
p=change(p,'progress=sum','if self.mode=="expected",margin=expected;end\n                    progress=sum')
(target/'Policy.m').write_text(p)
g=change((src/'geometry.m').read_text(),'loss,margin]','loss,margin,expected]')
g=change(g,'loss=Inf;margin=0;', 'loss=Inf;margin=0;expected=0;')
g=change(g,'margin=max(0,max(sum(spill.*(H*spill),1)));','energy=max(0,sum(spill.*(H*spill),1));margin=max(energy);expected=mean(energy);')
(target/'geometry.m').write_text(g)
b=(H/'batch11.m').read_text().replace('batch11(','extra11(').replace("if worker==1","cd(fullfile(here,'sensitivity'));\nassert(contains(which('joint11.Policy'),'sensitivity'));\nif worker==1")
(H/'extra11.m').write_text(b)
(H/'extra.sh').write_text((H/'launch.sh').read_text().replace('batch11(','extra11('))
q=list(design(['servo','expected']));np.random.RandomState(488).shuffle(q)
# Balance the 22-turn trials across workers deterministically.
q.sort(key=lambda z:-len(z['pattern']))
(H/'extra.json').write_text(json.dumps(q,indent=1)+'\n')
