if ~isempty(self.judge.prev)
                % The previous command is the one actually applied. Integrate its
                % tracking error using only the belt measurements now available.
                first=self.judge.prev;
                err=[self.mid-last;self.mid+last]-.5*(nav(7:8)+first(5)+[-first(3);first(3)]);
                j=self.judge.n+1;
                if j+1>size(self.mem10,1), self.mem10(end+1024,6)=0; end
                rr=[.25 .25 .5 .5 .75 .75];
                self.mem10(j+1,:)=rr.*self.mem10(j,:)+(1-rr).*repmat(err',1,3);
            end
