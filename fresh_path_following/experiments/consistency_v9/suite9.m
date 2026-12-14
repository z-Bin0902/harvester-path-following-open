function suite9(project,here,manifest,worker,count)
setup9(project,here);
if worker==1 && ~strcmp(manifest,'stress'),exam8(project,here,manifest);end
batch9(project,here,manifest,worker,count);
end
