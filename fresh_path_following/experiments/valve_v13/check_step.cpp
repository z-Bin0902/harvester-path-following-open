#include "api.hpp"
#include "ACTUATOR"
#include "fine.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
int main(int,char**argv){
    std::ifstream stream(argv[1]);std::string line;std::getline(stream,line);
    bool w=atoi(argv[2]);double z=atof(argv[3]),lag=atof(argv[4]),ph=atof(argv[5]),ref=atof(argv[6]);
    Hydraulic base(w,z,lag,ph,{0,0,0,1},w?0:.36);
    Fine fine(w,z,lag,ph,{0,0,0,1},w?0:.36);
    double xy=0,v=0,h=0;int count=0;
    while(std::getline(stream,line)){
        std::replace(line.begin(),line.end(),',',' ');std::istringstream s(line);
        double r[41];for(auto &n:r)s>>n;
        if(r[40])break;
        if(count==0)base=Hydraulic(w,z,lag,ph,{r[4],r[5],r[6],r[7]},w?0:.36);
        auto before=base.read();
        assert(hypot(before.x-r[4],before.y-r[5])<1.e-5);
        fine.x=base.x;fine.t=base.t;fine.oldKg=base.oldKg;fine.hand=base.hand;fine.fluid=base.fluid;
        fine.left=base.left;fine.right=base.right;fine.pressure=base.pressure;
        Command cmd{r[12],int(r[13]),int(r[14]),r[15]};
        base.step(cmd,r[0],r[26],int(r[27]),ref,true);fine.step(cmd,r[0],r[26],int(r[27]),ref,true);
        assert(base.valid&&fine.valid);
        auto a=base.read(),b=fine.read();
        xy=std::max(xy,hypot(a.x-b.x,a.y-b.y));v=std::max(v,abs(a.v-b.v));h=std::max(h,abs(a.psi-b.psi));count++;
    }
    std::cout<<count<<" "<<xy<<" "<<v<<" "<<h<<std::endl;
}
