tag9=self.variant9;
                    if any(tag9==["sync","repeat"])
                        [lambda,shift,self.lookup,velocity]=sync8.update(self,plan,lambda,firstPlan);
                    else
                        self.variant9="direct";
                        [lambda,shift,self.lookup,velocity]=history9.update(self,firstPlan);
                        self.variant9=tag9;
                        if ~any(tag9==["direct","directRepeat"])
                            [l8,b8,r8,v8]=sync8.update(self,plan,lambda,firstPlan);
                            assert(isequal(l8(6:16),lambda(6:16)));
                            if tag9=="speedOnly"
                                % Preserve the V8.1 steering dynamics. Use the new speed projection.
                                shift=b8;lambda=l8;
                            elseif tag9=="oldSpeed"
                                self.lookup=r8;velocity=v8;
                            else
                                assert(any(tag9==["nominal","sensitivity"]));
                                % Express the same V8.1 / V9 affine maps on the same basis.
                                ext=zeros(8,3,16);ext(1:6,:,:)=b8;
                                for h9=1:5
                                    ext(1:6,:,h9)=b8(:,:,h9)+(l8(h9)-lambda(h9))*delta(:,:,2);
                                end
                                if tag9=="nominal"
                                    shift=split9.align(x,slow(:,:,2),delta(:,:,2),lambda,shift,ext,firstPlan(:,2));
                                else
                                    shift=split9.align(x,slow(:,:,2),delta(:,:,2),lambda,ext,shift,firstPlan(:,2));
                                    self.lookup=r8;velocity=v8;
                                end
                            end
                        end
                    end
