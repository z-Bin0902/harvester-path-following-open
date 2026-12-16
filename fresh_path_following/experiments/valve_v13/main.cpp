#include "api.hpp"
#include "policy.hpp"
#include "hydraulic.hpp"
#include <fstream>
#include <iomanip>
#include <random>
#include <iostream>
// Scenario definition and truth for the simulation harness only.
int main(int argc,char **argv){
    if(argc!=15&&argc!=21)return 2;
    std::ifstream in(argv[1]);std::ofstream out(argv[2]);assert(in&&out);
    Path path; Ref row;
    while(in>>row.s>>row.x>>row.y>>row.h>>row.k)path.v.push_back(row);
    assert(path.v.size()>500);
    bool wheel=std::string(argv[3])=="wheel";std::string mode=argv[4];
    int seed=atoi(argv[5]),quantum=atoi(argv[8]);
    double z=atof(argv[6]),lag=atof(argv[7]),vref=atof(argv[9]),event=atof(argv[10]);
    int soft=atoi(argv[11]),wave=atoi(argv[12]);double phase=atof(argv[13]),unload=atof(argv[14]);
    assert(quantum>0&&200%quantum==0&&quantum%5==0);
    std::mt19937 rng(seed);std::normal_distribution<double> noise;
    Nav init{.5, .135*std::sin(seed*.364),.028*std::cos(seed*.765),.84*vref};
    Hydraulic plant(wheel,z,lag,phase,init,.36);
    Policy ctl(wheel,mode);Wire wire{wheel,quantum,{wheel?0.:.36,0,0,0}};
    if(argc==21)ctl.configure(atof(argv[15]),atof(argv[16]),atof(argv[17]),atof(argv[18]),atof(argv[19]),atof(argv[20]));
    else assert(mode!="pursuit" && mode!="twist" && mode!="valvepd");
    int cursor=0,unsafe=0;bool heavy=false,done=false;double S=0;
    out<<"time,s,ey,heading,x,y,psi,v,mx,my,mpsi,mv,current,side,ms,hand_target_deg,signed_action,unconstrained,yaw_predict,measured_yaw,gain,lever,updates,critic_e,critic_h,critic_samples,kg,soft,left_diagnostic,right_diagnostic,brake_left,brake_right,locked_ms_last_interval,steering_wheel_deg,rear_deg,pressure_diagnostic,speed_ref,current_correction,speed_prediction,drive_updates,stop\n";
    out<<std::setprecision(13);
    for(int i=0;;i++){
        double clock=i*dt;auto n=plant.read();double err;auto f=path.project(n,cursor,err);
        S=f.s;double hd=wrap(n.psi-f.h);
        auto a=Nav{n.x+.004*noise(rng),n.y+.004*noise(rng),n.psi+.0014*noise(rng),n.v+.008*noise(rng)};
        if(S>=event)heavy=true;
        if(S>=unload)done=true;
        bool loaded=heavy&&!done;
        double kg=loaded?2100:200;
        unsafe=abs(err)>2||abs(hd)>M_PI/2?unsafe+1:0;
        int stop=!plant.valid?4:unsafe>=6?2:S>=path.length()-.12&&hypot(n.x-path.v.back().x,n.y-path.v.back().y)<2?1:clock>1.8*path.length()/vref+35?3:0;
        auto c=stop?Command{}:ctl.decide(path,a,wire.last,wire,vref);
        out<<clock<<','<<S<<','<<err<<','<<hd<<','<<n.x<<','<<n.y<<','<<n.psi<<','<<n.v<<','<<a.x<<','<<a.y<<','<<a.psi<<','<<a.v<<','
           <<c.current<<','<<c.side<<','<<c.ms<<','<<c.hand<<','<<c.signedInput(wheel)<<','<<ctl.ideal<<','<<ctl.pred<<','<<ctl.rate<<','<<ctl.dc<<','<<ctl.model.lever
           <<','<<ctl.model.n<<','<<ctl.critic.w[0]<<','<<ctl.critic.w[1]<<','<<ctl.critic.n<<','<<kg<<','<<(soft&&loaded)<<','<<(wheel?0.:plant.t[6])<<','<<(wheel?0.:plant.t[7])<<','
           <<plant.left<<','<<plant.right<<','<<plant.lock<<','<<plant.hand<<','<<plant.x[14]/rad<<','<<plant.pressure<<','<<ctl.speedRef<<','<<ctl.trim<<','<<ctl.nextV<<','<<ctl.longitudinal.n<<','<<stop<<'\n';
        if(stop)break;
        if(!std::isfinite(n.x+n.v+n.y+n.psi+c.current+c.hand))return 3;
        plant.step(c,clock,kg,soft&&loaded,vref,wave);
    }
}
