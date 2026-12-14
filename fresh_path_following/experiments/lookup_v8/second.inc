% Keep the previous speed choice and give every arm exactly one more solve.
                self.stage1=self.support;
                firstPlan=reshape(self.stage1(33:64),16,2);
                [lambda,shift,self.lookup]=lookup_v8.update(self,plan,lambda,firstPlan);
                if any(self.variant8==["joint","rate","rateSlip"])
                    [u,which,actual,rec,preview]=action_v6.geometry(x,slow,a,chosenV,w,ub,ur,old,controller,delta,lambda);
                    assert(abs(u-firstPlan(1,1))<1e-8);
                else
                    [u,which,actual,rec,preview]=lookup_v8.geometry(x,slow,a,chosenV,w,ub,ur,old,controller,delta,lambda,shift);
                end
                self.support=[lambda(:);plan(:);preview(:)]';
