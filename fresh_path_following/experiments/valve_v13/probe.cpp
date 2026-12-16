#include "api.hpp"
#include "hydraulic.hpp"
#include <fstream>
#include <iomanip>
// Identical-state pulse tests. A common prefix is copied including command queues.
int main(){
    std::ofstream out("runs/probe.csv");
    out<<std::setprecision(12)<<"kind,z,age,level,input,time,v,yaw_deg,rear_deg,hand_deg,inner,locked_ms\n";
    for(bool wh:{false,true})for(double z:{-.8,0.,.8})for(double level:wh?std::vector<double>{1.2,2.}:std::vector<double>{.35,.45,.55}){
        Hydraulic base(wh,z,.24,0.,{0.,0.,0.,1.},wh?0:level);
        Command straight{wh?0:level,0,0,0};
        for(int tick=0;tick<=800;tick++){
            if(tick==50||tick==800){
                for(int u:wh?std::vector<int>{0,-180,180}:std::vector<int>{0,-200,-100,-40,40,100,200}){
                    auto plant=base;
                    auto first=plant.read();
                    for(int k=0;k<=25;k++){
                        auto obs=plant.read();
                        out<<(wh?"wheel":"track")<<','<<z<<','<<tick*dt<<','<<level<<','<<u<<','<<k*dt<<','<<obs.v<<','<<(obs.psi-first.psi)/rad<<','
                          <<plant.x[14]/rad<<','<<plant.hand<<','<<plant.t[u<0?7:6]<<','<<plant.lock<<'\n';
                        auto cmd=straight;
                        if(!wh&&k==0&&u){cmd.side=u>0?1:-1;cmd.ms=abs(u);}
                        if(wh)cmd.hand=clip(u,-60.*(k+1),60.*(k+1));
                        plant.step(cmd,(tick+k)*dt,200,0,wh?level:1.,false);
                        assert(plant.valid);
                    }
                }
            }
            base.step(straight,tick*dt,200,0,wh?level:1.,false);
            assert(base.valid);
        }
    }
}
