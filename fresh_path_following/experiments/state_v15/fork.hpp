#pragma once
// Detached counterfactual evaluation. The core is read-only and never
// observes this simulator, an alternative action, or a forecast error here.
struct Pose {
    double x=0,y=0,h=0,v=0;
    void integrate(double r,double next,double arm){
        double a=h+.5*dt*r,b=.5*(v+next);
        x+=dt*(b*std::cos(a)-arm*r*std::sin(a));
        y+=dt*(b*std::sin(a)+arm*r*std::cos(a));
        h+=dt*r;v=next;
    }
    void smooth(const Response& m,const Kernel& a,const Kernel& u){
        auto imp=m.impulse();double r=m.weights[D-1];
        for(int j=0;j<L;j++)r+=imp[j]*a[j];
        integrate(r,m.predictSpeed(a,u,v),m.arm);
    }
    Pose mix(const Pose& other,double p)const{
        return {x+(other.x-x)*p,y+(other.y-y)*p,h+(other.h-h)*p,v+(other.v-v)*p};
    }
};
void probe(std::ostream& out,const Plant& state,const Core& core,int tick,Target last,
           Nav nav,int kg,int soil,int since){
    auto before=state.read();auto& bank=core.bank;
    for(int dir:{-1,0,1})for(int dv:{-1,1}){
        auto clone=state;
        Kernel a=core.hist,u=core.speed;
        Target cmd=last;
        Pose fixed{0,0,0,nav.v},fit=fixed,x=fixed,y=fixed;
        Memory main=bank.main.start,other=bank.other.start;
        auto mixed=core.fit;
        for(int i=0;i<D;i++)mixed.weights[i]=core.base.weights[i]+core.weight*(mixed.weights[i]-core.base.weights[i]);
        Pose gated=fixed;
        double applied=0;int turns=0;
        for(int j=0;j<10;j++){
            cmd.omega=clip(dir*.145,cmd.omega-.048,cmd.omega+.048);
            cmd.v=clip(core.cruise+dv*.18,cmd.v-.125,cmd.v+.125);
            for(int i=L-1;i>0;i--){a[i]=a[i-1];u[i]=u[i-1];}
            a[0]=cmd.omega;u[0]=cmd.v;
            fixed.smooth(core.base,a,u);fit.smooth(core.fit,a,u);gated.smooth(mixed,a,u);
            if(bank.trust>0){
                bank.main.forecast(main,cmd);bank.other.forecast(other,cmd);
                x.integrate(main.r,main.v,core.fit.arm);y.integrate(other.r,other.v,core.fit.arm);
            }
            clone.bus.write(clone.kind,cmd,clone.z,tick+j);clone.step(tick+j,kg,soil);
            assert(clone.valid);
            applied+=dt*cmd.omega;turns+=int(abs(cmd.omega)>.04);
            if(j!=0&&j!=4&&j!=9)continue;
            auto n=clone.read();
            double c=cos(before.psi),s=sin(before.psi),dx=n.x-before.x,dy=n.y-before.y;
            Pose truth{c*dx+s*dy,c*dy-s*dx,wrap(n.psi-before.psi),n.v};
            double p=.5*std::exp(-std::max(0.,bank.gap)/.07);
            Pose joint=gated.mix(x.mix(y,p),bank.trust);
            out<<tick<<','<<since<<','<<dir<<','<<dv<<','<<j+1<<','<<applied<<','<<turns<<','
               <<before.v<<','<<core.weight<<','<<bank.trust<<','<<core.rel.coverage<<','
               <<bank.trust*abs(x.h-y.h)/rad<<','<<truth.h/rad<<','<<truth.v<<','<<truth.x<<','<<truth.y;
            for(auto m:{fixed,fit,gated,joint})
                out<<','<<wrap(m.h-truth.h)/rad<<','<<m.v-truth.v<<','<<100*hypot(m.x-truth.x,m.y-truth.y);
            out<<'\n';
        }
    }
}
