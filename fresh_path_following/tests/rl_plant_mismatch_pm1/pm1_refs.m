function pm1_refs(root,out)
%PM1_REFS Read-only extraction of the K0 references of docs/RL_PLANT_MISMATCH_PM1_PROTOCOL.md: Plant and
% controller-nominal metadata of the C1 K0 records (F, FG, MPG, MP5H) and the R4 M-s04 C1 records.
root=char(root); out=char(out); addpath(root,fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
c1=fullfile(root,'results','mpc_confirm_c1_20261028','matrix');
r4=fullfile(root,'results','rl_bc_coverage_r4_20261112','roll_M_s04');
speeds=repmat([.8 1 1.25 2],1,4);
refs=struct(); listing=struct([]);
for n=1:16
    fast=speeds(n)>1.5;
    keys={sprintf('rl_s%02d',n),fullfile(r4,sprintf('c1_s%02d',n),'run.mat'); ...
        sprintf('f_s%02d',n),fullfile(c1,sprintf('f_k0_s%02d',n),'run.mat')};
    if fast
        keys(end+1,:)={sprintf('mp5h_s%02d',n),fullfile(c1,sprintf('mp5h_k0_s%02d',n),'run.mat')}; %#ok<AGROW>
    else
        keys(end+1,:)={sprintf('mpg_s%02d',n),fullfile(c1,sprintf('mpg_k0_s%02d',n),'run.mat')}; %#ok<AGROW>
        keys(end+1,:)={sprintf('fg_s%02d',n),fullfile(c1,sprintf('fg_k0_s%02d',n),'run.mat')}; %#ok<AGROW>
    end
    for k=1:size(keys,1)
        z=load(keys{k,2},'r');
        refs.(keys{k,1})=pm1_meta(z.r);
        listing=[listing struct('key',string(keys{k,1}),'record',string(erase(keys{k,2},[root filesep])))]; %#ok<AGROW>
    end
end
save(fullfile(out,'k0_meta.mat'),'refs','listing','-v7');
fid=fopen(fullfile(out,'k0_meta.json'),'w');
fprintf(fid,'%s\n',jsonencode(struct('refs',refs,'listing',listing,'conclusion_allowed',false),'PrettyPrint',true)); fclose(fid);
fprintf('REFS_FINISH count=%d\n',numel(listing));
end
