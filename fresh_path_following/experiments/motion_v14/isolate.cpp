#include "plant.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
// Replay nominal held commands. Only the simulator is included.
int main(int argc,char** argv){
    assert(argc==7);
    double z=atof(argv[3]),lag=atof(argv[4]),ph=atof(argv[5]),goal=atof(argv[6]);
    std::ifstream file(argv[1]);std::string line;std::getline(file,line);
    std::ofstream out(argv[2]);out<<std::setprecision(13);
    out<<"ticks,turn,change_v,phase,initial_v,nominal_deg,speed_only_deg,switch_only_deg,both_deg,nominal_turns,switch_turns,nominal_end_v,switch_end_v\n";
    Plant a(Brake,z,lag,ph,{0,0,0,1},goal);
    Target last{goal,0};
    for(int k=0;k<=300;k++){
        assert(std::getline(file,line));
        std::replace(line.begin(),line.end(),',',' ');std::istringstream f(line);
        double row[26];for(double& x:row)f>>x;
        if(!k)a=Plant(Brake,z,lag,ph,{row[4],row[5],row[6],row[7]},goal);
        auto n=a.read();assert(hypot(n.x-row[4],n.y-row[5])<1e-5);
        assert(row[24]==200 && !row[25]);
        if(k==0||k==20||k==40||k==80||k==160||k==300){
            for(int dir:{-1,0,1})for(int dv:{-1,1}){
                std::array<Plant,4> branches{a,a,a,a};
                int turns[4]={};
                Target u=last;
                for(int j=0;j<10;j++){
                    u.omega=clip(dir*.145,u.omega-.048,u.omega+.048);
                    u.v=clip(goal+.18*dv,u.v-.125,u.v+.125);
                    for(int m=0;m<4;m++){
                        auto& p=branches[m];Target cmd=u;
                        if(m&1)cmd.v*=.92;
                        int previous=p.bus.out.side;
                        p.bus.write(Brake,cmd,z,k+j);
                        if(m&2)p.bus.out.side=abs(cmd.omega)>=.115?(cmd.omega>0?1:-1):
                                abs(cmd.omega)<.075?0:previous;
                        turns[m]+=abs(p.bus.out.side);
                        p.step(k+j,200,0);assert(p.valid);
                    }
                }
                out<<k<<','<<dir<<','<<dv<<','<<a.bus.remainder<<','<<n.v;
                for(auto &p:branches)out<<','<<wrap(p.read().psi-n.psi)/rad;
                out<<','<<turns[0]<<','<<turns[2]<<','<<branches[0].read().v<<','<<branches[2].read().v<<'\n';
            }
        }
        assert(row[16]==1);
        last={row[14],row[15]};a.bus.write(Brake,last,z,k);a.step(k,200,0);
    }
}
