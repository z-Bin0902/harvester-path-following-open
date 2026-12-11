function bend_json(file,value)
tmp=[char(file) '.partial']; fid=fopen(tmp,'w'); assert(fid>=0);
guard=onCleanup(@()fclose(fid)); fwrite(fid,jsonencode(value),'char');clear guard;
movefile(tmp,file,'f');
end
