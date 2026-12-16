#pragma once
// Two receding-horizon interventions. Keep the original policy or use
// exactly the same fitted smooth planner for the next 16 frames. Starting
// histories match, navigation white-noise draws match, future paths can differ.
void closed(std::ostream& out,const Plant& start,const Core& before,const Path& path,
            int cursor,int tick,double event,bool loaded,int soft,Target last,Nav nav,
            const std::mt19937& rng0,const std::normal_distribution<double>& noise0){
    for(int choice=0;choice<2;choice++){
        auto c=before;auto clone=start;auto rng=rng0;auto noise=noise0;
        auto cmd=last;auto obs=nav;bool on=loaded;int j=cursor;
        if(!choice)c.mode="online"; // same 4s-onset speed, smooth dynamics and TD
        for(int i=0;i<16;i++){
            cmd=c.decide(path,obs,cmd,true);
            clone.bus.write(clone.kind,cmd,clone.z,tick+i);
            clone.step(tick+i,on?2100:200,on&&soft);assert(clone.valid);
            auto a=clone.read();double e=0;auto f=path.project(a,j,e);
            double h=wrap(a.psi-f.h);
            on|=f.s>=event;
            out<<tick<<','<<choice<<','<<i+1<<','<<e*100<<','<<h<<','<<cmd.v<<','<<cmd.omega<<','
               <<a.v<<','<<a.x<<','<<a.y<<','<<(choice?c.use:0)<<','<<f.s<<'\n';
            obs={a.x+.004*noise(rng),a.y+.004*noise(rng),a.psi+.0014*noise(rng),a.v+.008*noise(rng)};
        }
    }
}
