#include "core.hpp"
#include "plant.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <random>
#include "fork.hpp"
int main(int argc,char **argv){
    if(argc!=15)return 2;
    std::ifstream src(argv[1]);std::ofstream out(argv[2]);assert(out&&src);
    Path path;Ref v;
    while(src>>v.s>>v.x>>v.y>>v.h>>v.k)path.v.push_back(v);
    assert(path.v.size()>1000);
    std::string mode=argv[3];int kind=atoi(argv[4]),seed=atoi(argv[5]);
    double z=atof(argv[6]),lag=atof(argv[7]),ref=atof(argv[8]),event=atof(argv[9]),ph=atof(argv[10]);
    int soft=atoi(argv[11]),miss=atoi(argv[12]),branch=atoi(argv[13]);
    assert(kind>=0&&kind<3);
    Nav init{.4,.13*std::sin(seed*.364),.030*std::cos(seed*.765),.82*ref};
    Plant plant(Chassis(kind),z,lag,ph,init,ref);
    plant.bus.alternate=atoi(argv[14]);
    Core ctl(mode,ref);
    std::mt19937 rng(seed);std::normal_distribution<double> noise;
    int cursor=0,bad=0,load=-1;bool loaded=false;
    Target last{ref,0};
    std::ofstream test;
    if(branch){
        test.open(std::string(argv[2])+".fork");assert(test);
        test<<std::setprecision(13)<<"ticks,since_load,turn,change_v,horizon,requested_rad,active,v0,weight,trust,coverage,spread_deg,true_deg,true_v,true_x,true_y";
        for(auto prefix:{"fixed","fit","gated","joint"})
            for(auto field:{"deg","speed","cm"})test<<','<<prefix<<'_'<<field;
        test<<'\n';
    }
    out<<std::setprecision(13);
    out<<"t,s,ey,heading,x,y,psi,v,mx,my,mpsi,mv,request_v,request_omega,held_v,held_omega,sent,register_a,register_b,side,stamp,applied_stamp,lockL_ms,lockR_ms,kg,soil,model_n,td_n,using_fit,arm,gain,value_e,value_h,rate_pred,speed_pred,risk,weight,excite,coverage,trust,encoder,gap,stop\n";
    for(int k=0;;k++){
        auto n=plant.read();double e=0;
        auto f=path.project(n,cursor,e);double h=wrap(n.psi-f.h);
        Nav nav{n.x+.004*noise(rng),n.y+.004*noise(rng),n.psi+.0014*noise(rng),n.v+.008*noise(rng)};
        if(!loaded&&f.s>=event){loaded=true;load=k;}
        int kg=loaded?2100:200,soil=loaded&&soft;
        bad=(abs(e)>2||abs(h)>M_PI/2)?bad+1:0;
        int stop=!plant.valid?4:bad>=6?2:(f.s>=path.length()-.12&&hypot(n.x-path.v.back().x,n.y-path.v.back().y)<2)?1:k*dt>1.8*path.length()/ref+35?3:0;
        bool send=!stop && (!miss || !(k%41==11||k%41==12||k%53==28));
        if(!stop){
            auto prev=last;
            last=ctl.decide(path,nav,last,send);
            if(branch&&(k==0||k==20||k==40||k==80||k==160||k==300||(loaded&&(k==load+30||k==load+80)))){
                probe(test,plant,ctl,k,prev,nav,kg,soil,loaded?k-load:-1);
            }
            if(send)plant.bus.write(plant.kind,last,z,k);
            assert(last.v==plant.bus.held.v&&last.omega==plant.bus.held.omega);
        }
        auto c=plant.bus.out;
        out<<k*dt<<','<<f.s<<','<<e<<','<<h<<','<<n.x<<','<<n.y<<','<<n.psi<<','<<n.v<<','<<nav.x<<','<<nav.y<<','<<nav.psi<<','<<nav.v<<','
           <<ctl.planned.v<<','<<ctl.planned.omega<<','<<last.v<<','<<last.omega<<','<<send<<','<<c.a<<','<<c.b<<','<<c.side<<','<<c.stamp<<','
           <<plant.active.stamp<<','<<plant.lockL<<','<<plant.lockR<<','<<kg<<','<<soil<<','<<ctl.fit.n<<','<<ctl.value.n<<','<<ctl.enabled<<','
           <<ctl.arm<<','<<ctl.dc<<','<<ctl.value.w[0]<<','<<ctl.value.w[1]<<','<<ctl.pred<<','<<ctl.predSpeed<<','<<ctl.risk<<','<<ctl.weight<<','<<ctl.rel.excite<<','<<ctl.rel.coverage<<','<<ctl.bank.trust<<','<<ctl.bank.best<<','<<ctl.bank.gap<<','<<stop<<'\n';
        if(stop)break;
        plant.step(k,kg,soil);
        assert(std::isfinite(n.x+n.y+n.psi+n.v));
    }
}
