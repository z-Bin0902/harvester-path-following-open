#pragma once
// Retrospective diagnostic only. Compare the actual two candidate plans
// from one decision, including the commands still in flight, on copies.
struct Score {
    double e=0,cost=0,x=0,y=0,h=0,speed=0;
    int streak=0;
};
void evaluate(std::ostream& out,const Plant& start,const Core& ctl,const Path& path,
              int cursor,int tick,double event,bool loaded,double goal,int soft){
    auto initial=start.read();double drive=ctl.planned.v;
    constexpr int n=16;
    double gate=ctl.bank.trust,second=.5*std::exp(-std::max(0.,ctl.bank.gap)/.07);
    if(second<=.001)second=0;
    auto sq=[](double x){return x*x;};
    for(int choice=0;choice<2;choice++){
        auto w=choice?ctl.warm:ctl.anchor;
        if(!choice){
            double last=ctl.hist[0];
            for(auto& a:w)a=last=clip(clip(a,last-.048,last+.048),-.415,.415);
        }
        auto clone=start;
        double dev=0;
        auto predict=[&](const Dynamics& model){
            Score z;auto m=model.start;
            int idx=ctl.cursor;
            double e=0;auto f=path.project(ctl.prev,idx,e);
            double s=f.s,h=ctl.heading,last=ctl.hist[0],db=0;
            int streak=0,past=0;
            for(int j=0;j<n;j++){
                double before=m.v;model.forecast(m,{drive,w[j]});
                if(m.ev[0]!=0)streak=past==m.ev[0]?streak+1:1;
                else streak=0;
                past=m.ev[0];z.streak=std::max(z.streak,streak);
                double v=.5*(before+m.v);
                double vs=clip((v*std::cos(h)-ctl.arm*m.r*std::sin(h))/std::max(.5,1-e*path.at(s).k),0.,3.5);
                double k=path.at(s+.5*dt*vs).k;s+=dt*vs;
                double delta=m.r-vs*k;
                e+=dt*(v*std::sin(h+.5*dt*delta)+ctl.arm*m.r*std::cos(h+.5*dt*delta));h+=dt*delta;
                db=h+ctl.arm*k;
                z.e+=sq(e);z.cost+=sq(e)+.46*sq(db)+.55*sq(w[j]-last)+.008*sq(w[j])+.009*sq(goal-v);
                last=w[j];z.h+=dt*m.r;
            }
            z.cost+=(1+.55*ctl.value.w[0])*sq(e)+(.3+.55*ctl.value.w[1])*sq(db);
            z.speed=m.v;return z;
        };
        auto a=predict(ctl.bank.main),b=predict(ctl.bank.other);
        for(int j=0;j<Look;j++)dev+=sq(w[j]-ctl.anchor[j]);
        double c=gate*(a.cost+(b.cost-a.cost)*second)+(.003+(1-gate)*.5)*dev;
        double pred=100*sqrt((a.e+(b.e-a.e)*second)/n);
        Score real;
        bool on=loaded;int idx=cursor;
        for(int j=0;j<n;j++){
            clone.bus.write(clone.kind,{drive,w[j]},clone.z,tick+j);
            clone.step(tick+j,on?2100:200,on&&soft);
            assert(clone.valid);
            auto nav=clone.read();double e=0;auto f=path.project(nav,idx,e);
            on|=f.s>=event;
            real.e+=sq(e);
        }
        int longest=0,run=0,prev=0;
        auto& bank=ctl.bank;
        for(int j=0;j<std::min(Back,bank.k);j++){
            int t=bank.cells[bank.best].log[(bank.k+Back+Tap-j)%(Back+Tap)];
            run=t==0?0:t==prev?run+1:1;longest=std::max(longest,run);prev=t;
        }
        auto last=clone.read();
        out<<tick<<','<<choice<<','<<ctl.check.lower<<','<<gate<<','<<drive<<','<<w[0]<<','<<c<<','<<pred<<','
           <<100*sqrt(real.e/n)<<','<<abs(wrap(last.psi-initial.psi-a.h-second*(b.h-a.h)))/rad<<','
           <<abs(last.v-a.speed-second*(b.speed-a.speed))<<','<<longest<<','<<a.streak<<','<<abs(b.h-a.h)/rad<<','<<loaded<<'\n';
    }
}
