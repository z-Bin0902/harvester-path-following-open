function boot_extra_worker(root,manager,folder)
out=fileparts(manager);
addpath(fullfile(out,'runtime'),'-begin');
continual_worker(root,out,folder);
end
