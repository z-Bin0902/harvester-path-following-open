#include "core.hpp"
#include "plant.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <random>
// Branch the simulator including its delayed register and hidden internal state.
// The learner sees no branch outcome. Test model and prior on identical new commands.
void probe(std::ostream& out,const Plant& state,Core core,int tick,Target last,Nav nav){
    auto before=state.read();
    for(int dir:{-1,0,1})for(int dv:{-1,1}){
        auto clone=state;
        Kernel a=core.hist,u=core.speed;
        auto prior=core.base,learned=core.fit;
        double rateA=0,rateB=0,truth=0,errA=0,errB=0,veA=nav.v,veB=nav.v,evA=0,evB=0;
        Target cmd=last;double energy=0;
        for(double w:a)energy+=w*w;
        for(int j=0;j<10;j++){
            double w=dir*.145;
            cmd.omega=clip(w,cmd.omega-.048,cmd.omega+.048);
            cmd.v=clip(core.cruise+dv*.18,cmd.v-.125,cmd.v+.125);
            for(int i=L-1;i>0;i--){a[i]=a[i-1];u[i]=u[i-1];}
            a[0]=cmd.omega;u[0]=cmd.v;
            auto rate=[&](const Response& m){
                auto r=m.impulse();double v=m.weights[D-1];
                for(int i=0;i<L;i++)v+=a[i]*r[i];
                return v;
            };
            double ra=rate(prior),rb=rate(learned);
            veA=prior.predictSpeed(a,u,veA);veB=learned.predictSpeed(a,u,veB);
            double p=clone.read().psi;
            clone.bus.write(clone.kind,cmd,clone.z,tick+j);clone.step(tick+j,200,0);
            assert(clone.valid);
            auto actual=clone.read();double r=wrap(actual.psi-p)/dt;
            errA+=std::pow(r-ra,2);errB+=std::pow(r-rb,2);
            evA+=std::pow(actual.v-veA,2);evB+=std::pow(actual.v-veB,2);
            rateA+=ra*dt;rateB+=rb*dt;truth+=r*dt;
        }
        out<<tick<<','<<dir<<','<<dv<<','<<before.v<<','<<energy<<','<<truth/rad<<','<<rateA/rad<<','<<rateB/rad<<','
            <<sqrt(errA/10)/rad<<','<<sqrt(errB/10)/rad<<','<<sqrt(evA/10)<<','<<sqrt(evB/10)<<'\n';
    }
}
int main(int argc,char **argv){
    if(argc!=14)return 2;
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
    Core ctl(mode,ref);
    std::mt19937 rng(seed);std::normal_distribution<double> noise;
    int cursor=0,bad=0;bool loaded=false;
    Target last{ref,0};
    std::ofstream test;
    if(branch){
        test.open(std::string(argv[2])+".fork");assert(test);
        test<<"ticks,turn,change_v,v0,energy,heading_deg,fixed_deg,fit_deg,fixed_rate,fit_rate,fixed_speed,fit_speed\n";
    }
    out<<std::setprecision(13);
    out<<"t,s,ey,heading,x,y,psi,v,mx,my,mpsi,mv,request_v,request_omega,held_v,held_omega,sent,register_a,register_b,side,stamp,applied_stamp,lockL_ms,lockR_ms,kg,soil,model_n,td_n,using_fit,arm,gain,value_e,value_h,rate_pred,speed_pred,risk,stop\n";
    for(int k=0;;k++){
        auto n=plant.read();double e=0;
        auto f=path.project(n,cursor,e);double h=wrap(n.psi-f.h);
        Nav nav{n.x+.004*noise(rng),n.y+.004*noise(rng),n.psi+.0014*noise(rng),n.v+.008*noise(rng)};
        loaded|=f.s>=event;
        bad=(abs(e)>2||abs(h)>M_PI/2)?bad+1:0;
        int stop=!plant.valid?4:bad>=6?2:(f.s>=path.length()-.12&&hypot(n.x-path.v.back().x,n.y-path.v.back().y)<2)?1:k*dt>1.8*path.length()/ref+35?3:0;
        bool send=!stop && (!miss || !(k%41==11||k%41==12||k%53==28));
        if(!stop){
            auto prev=last;
            last=ctl.decide(path,nav,last,send);
            if(branch&&(k==0||k==20||k==40||k==80||k==160||k==300)){
                assert(!loaded);probe(test,plant,ctl,k,prev,nav);
            }
            if(send)plant.bus.write(plant.kind,last,z,k);
            assert(last.v==plant.bus.held.v&&last.omega==plant.bus.held.omega);
        }
        int kg=loaded?2100:200,soil=loaded&&soft;
        auto c=plant.bus.out;
        out<<k*dt<<','<<f.s<<','<<e<<','<<h<<','<<n.x<<','<<n.y<<','<<n.psi<<','<<n.v<<','<<nav.x<<','<<nav.y<<','<<nav.psi<<','<<nav.v<<','
           <<ctl.planned.v<<','<<ctl.planned.omega<<','<<last.v<<','<<last.omega<<','<<send<<','<<c.a<<','<<c.b<<','<<c.side<<','<<c.stamp<<','
           <<plant.active.stamp<<','<<plant.lockL<<','<<plant.lockR<<','<<kg<<','<<soil<<','<<ctl.fit.n<<','<<ctl.value.n<<','<<ctl.enabled<<','
           <<ctl.arm<<','<<ctl.dc<<','<<ctl.value.w[0]<<','<<ctl.value.w[1]<<','<<ctl.pred<<','<<ctl.predSpeed<<','<<ctl.risk<<','<<stop<<'\n';
        if(stop)break;
        plant.step(k,kg,soil);
        assert(std::isfinite(n.x+n.y+n.psi+n.v));
    }
}
