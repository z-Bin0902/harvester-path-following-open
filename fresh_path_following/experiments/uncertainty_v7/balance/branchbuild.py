from pathlib import Path
H=Path(__file__).resolve().parents[1];B=H/'balance'
def create():
    def put(f,s):
        p=B/f;p.parent.mkdir(exist_ok=True)
        if p.exists():assert p.read_text()==s
        else:p.write_text(s)
    s=(H/'+uncertainty_v7/Policy.m').read_text().replace('self.refNom=2-.4*self.caution;', '''if self.treatment=="drop",lambda(:)=0;end
                    self.refNom=2-.4*self.caution;''')
    put('+balance7/Policy.m',s)
    s=(H/'trial7.m').read_text().replace('function result=trial7(job,folder)','function branch7(job,folder,source)').replace('uncertainty_v7.Policy','balance7.Policy')
    s=s[:s.index('trace=nan(n,')]+(B/'branch.inc').read_text()+s[s.index('    function [st,z,fieldRow]=advance'):]
    s=s.replace('st.mid=mid;',"""if ~isempty(forced),mid=forced(j-start+1);end
        st.mid=mid;""")
    put('branch7.m',s)
if __name__=='__main__':create()
