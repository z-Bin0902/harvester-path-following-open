from data9 import *
def build():
    s=(B/'+lookup_v8/geometry.m').read_text()
    s=once(s,'for t=1:n','older=old;previousYaw=Z(1,:);\nfor t=1:n')
    s=once(s,"shift(:,:,t)'*[Z;U(t,:);old;one]","shift(:,:,t)'*[Z;U(t,:);old;one;Z(1,:)-previousYaw;old-older]")
    s=once(s,'    old=U(t,:);','    previousYaw=Z(1,:);older=old;old=U(t,:);')
    put('+history9/geometry.m',s)
    s=(B/'speed/+sync8/Policy.m').read_text().replace('variant8="rateSlip"','variant8="sync"\n        variant9="sync"')
    s=once(s,'                for j=1:numel(refs)','                if self.variant9=="cruise",refs(:)=2;end\n                for j=1:numel(refs)')
    s=s[:s.index('% Keep the previous')]+(H/'refine.inc').read_text()+s[s.index('                self.extra(2)'):]
    put('+history9/Policy.m',s)
    s=(B/'contrast/branch8.m').read_text().replace('branch8(','branch9(').replace('paired8.Policy','history9.Policy').replace('state.policy.variant8=mode;','state.policy.variant9=mode;')
    s=s[:s.index('turn=19')]+(H/'fork.inc').read_text()+s[s.index('    function [st,z,fieldRow]'):]
    put('branch9.m',s)
    s=(B/'speed/trial81.m').read_text().replace('trial81(','trial9(').replace('sync8.Policy','history9.Policy').replace('state.policy.variant8=mode;','state.policy.variant9=mode;')
    put('trial9.m',s)
if __name__=='__main__':build()
