function setup9(project,here)
root=fullfile(project,'experiments');
v3=fullfile(root,'feedback_v3');addpath(v3);setup_feedback(project,v3);
mem=fullfile(root,'memory_v5');act=fullfile(root,'action_v6');b=fullfile(root,'lookup_v8');
addpath(fullfile(root,'capacity_v4'),mem,fullfile(mem,'extended'),act,fullfile(act,'speed'),...
    fullfile(root,'uncertainty_v7'),fullfile(root,'uncertainty_v7','slip'),b,fullfile(b,'speed'),here);
end
