from data10 import *
def build():
    s=(Q/'+history9/geometry.m').read_text()
    s=once(s,"next=next+shift(:,:,t)'*[Z;U(t,:);old;one;Z(1,:)-previousYaw;old-older];","next=shift.map(:,:,t);")
    s=once(s,'older=old;previousYaw=Z(1,:);\n','')
    s=once(s,'previousYaw=Z(1,:);older=old;old=U(t,:);','old=U(t,:);')
    put('+latent10/geometry.m',s)
    s=(Q/'+history9/Policy.m').read_text()
    s=once(s,'        variant9="sync"','        variant9="sync"\n        mem10=zeros(1024,6)\n        latent=nan(1,35)')
    s=once(s,'            self.judge.observe',(H/'observe.inc').read_text().strip('\n')+'\n            self.judge.observe')
    s=once(s,'(1+double(self.variant9=="repeat"))','(1+double(any(self.variant9==["repeat","twice"])))')
    s=once(s,'                    else\n                        [lambda,shift,self.lookup,velocity]=history9.update(self,firstPlan);','''                    elseif any(self.variant9==["direct","history","pure","smooth","body"])
                        [lambda,shift,self.lookup,velocity]=history9.update(self,firstPlan);
                    else
                        [lambda,shift,self.lookup,velocity,self.latent]=latent10.update(self,firstPlan);''')
    s=once(s,'                    if size(shift,1)==6','''                    if isstruct(shift)
                        [u,which,actual,rec,preview]=latent10.geometry(x,slow,a,chosenV,w,ub,ur,old,controller,delta,lambda,shift);
                    elseif size(shift,1)==6''')
    put('+latent10/Policy.m',s)
    s=(Q/'trial9.m').read_text().replace('trial9(','trial10(').replace('history9.Policy','latent10.Policy')
    s=once(s,'for tick=1:n','latent=nan(n,35);truthForce=nan(n,2);\nfor tick=1:n\n    truthForce(tick,:)=state.x(9:10).\';')
    s=once(s,'        audit(tick,:)=','        latent(tick,:)=state.policy.latent;\n        audit(tick,:)=')
    s=once(s,"save(fullfile(folder,'trajectory.mat'),","latent=latent(1:tick,:);truthForce=truthForce(1:tick,:);\nsave(fullfile(folder,'trajectory.mat'),'latent','truthForce',")
    put('trial10.m',s)
if __name__=='__main__':build()
