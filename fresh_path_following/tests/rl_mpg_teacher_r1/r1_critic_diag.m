function r1_critic_diag(root,critDir,rollRoot,out)
%R1_CRITIC_DIAG Post-hoc diagnostic (read-only, disclosed as such): calibration of the saved R1 critics on the TRAIN
% (in-sample) and HOLDOUT complete rollouts, with Q = min(Q1,Q2) as declared and with Q = mean(Q1,Q2).
root=char(root); critDir=char(critDir); rollRoot=char(rollRoot); out=char(out); addpath(fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
res=struct('post_hoc',true,'conclusion_allowed',false);
for v={'A_obs_action','B_obs_action_remaining'}
    z=load(fullfile(critDir,['critic_' v{1} '.mat']),'critic1','critic2','useD');
    for set={'train_','hold_'}
        D=dir(fullfile(rollRoot,[set{1} '*'])); Q1=[];Q2=[];G=[];S=[];
        for k=1:numel(D)
            t=load(fullfile(rollRoot,D(k).name,'transitions.mat'),'tr'); tr=t.tr; if ~tr.complete, continue; end
            g=zeros(1,numel(tr.reward)); c=0; for j=numel(tr.reward):-1:1, c=double(tr.reward(j))+.99*c; g(j)=c; end
            x=[tr.obs;tr.action]; if z.useD, x=[x;single(tr.remaining)/50]; end
            x=dlarray(single(x),'CB');
            Q1=[Q1 double(extractdata(predict(z.critic1,x)))]; Q2=[Q2 double(extractdata(predict(z.critic2,x)))]; %#ok<AGROW>
            G=[G g]; S=[S [true false(1,numel(g)-1)]]; %#ok<AGROW>
        end
        S=logical(S);
        for agg={'min','mean'}
            if agg{1}=="min", Q=min(Q1,Q2); else, Q=(Q1+Q2)/2; end
            m=struct('start_rel_error_median',median(abs(Q(S)-G(S))./max(abs(G(S)),1e-6)), ...
                'mean_bias',mean(Q-G),'rmse_over_std',sqrt(mean((Q-G).^2))/std(G),'spearman',sp(Q,G), ...
                'critic_disagreement_rms',sqrt(mean((Q1-Q2).^2)),'ticks',numel(G));
            res.(v{1}).(erase(set{1},'_')).(agg{1})=m;
            fprintf('%s %s %s: start_med=%.3f bias=%.1f rmse/std=%.3f spearman=%.3f disagree=%.2f\n',v{1},set{1},agg{1}, ...
                m.start_rel_error_median,m.mean_bias,m.rmse_over_std,m.spearman,m.critic_disagreement_rms);
        end
    end
end
fid=fopen(fullfile(out,'critic_diag.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
end

function r=sp(a,b)
ra=rk(a(:)); rb=rk(b(:)); c=corrcoef(ra,rb); r=c(1,2);
end

function r=rk(x)
[~,i]=sort(x); r=zeros(size(x)); r(i)=1:numel(x); [~,~,j]=unique(x); m=accumarray(j,r,[],@mean); r=m(j);
end
