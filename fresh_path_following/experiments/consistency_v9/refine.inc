self.stage1=self.support;
                firstPlan=reshape(self.stage1(33:64),16,2);
                baseV=chosenV(1:5);
                for pass=1:(1+double(self.variant9=="repeat"))
                    if any(self.variant9==["sync","repeat","cruise"])
                        [lambda,shift,self.lookup,velocity]=sync8.update(self,plan,lambda,firstPlan);
                    else
                        [lambda,shift,self.lookup,velocity]=history9.update(self,firstPlan);
                    end
                    h=self.lookup(21:25)';
                    chosenV(1:5)=max(.3,min(3.4,baseV+(velocity(:)-baseV)./(1+h)));
                    self.trackSpeed=[baseV',chosenV(1:5)'];
                    if size(shift,1)==6
                        [u,which,actual,rec,preview]=lookup_v8.geometry(x,slow,a,chosenV,w,ub,ur,old,controller,delta,lambda,shift);
                    else
                        [u,which,actual,rec,preview]=history9.geometry(x,slow,a,chosenV,w,ub,ur,old,controller,delta,lambda,shift);
                    end
                    firstPlan=preview;
                end
                self.support=[lambda(:);plan(:);preview(:)]';
