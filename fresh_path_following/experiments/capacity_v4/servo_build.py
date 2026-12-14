from branch_build import V,one,write
x=(V/'+feedback_v3/velocity.m').read_text()
x=one(x,'=velocity(a,v,ref,mid,I,slope)','=preview(a,v,ref,mid,I,slope,bias)')
x=one(x,'vel=[s,s+delta]','vel=[s,s+delta]+bias')
write('+capacity_v4/preview.m',x)
