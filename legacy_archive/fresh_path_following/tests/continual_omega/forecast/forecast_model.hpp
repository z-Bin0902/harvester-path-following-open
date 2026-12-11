// Included after the shared bounded-sequence optimizer in the isolated forecast MEX.
namespace {
struct ForecastModel : Model {
    const double *speeds,*ax;
    double arcWeight,uncertainty;
    double scenario(const Plan& seq, double sign) const {
        const double dt=spec[0],limit=spec[1],step=spec[2];
        double e=x[0],h=x[1],delta=x[2],old=x[3],u=x[4];
        double station=0.,total=0.,weight=1.;
        for(int j=0;j<H;j++) {
            const double v=clamp(speeds[j]+sign*uncertainty*std::min(1.,(j+.5)/9.),.5,3.5);
            const double next=clamp(u+step*seq[j],-limit,limit);
            const double diff=clamp(ax[0]*(next-delta)+ax[1]*(delta-old)+ax[2]*(u-next),-step,step);
            const double mid=std::tan(delta+.5*diff),rate=diff/dt;
            const double yaw=v*(body[0]*mid+body[1]*rate+body[2]);
            const double lat=v*(body[3]*mid+body[4]*rate+body[5]);
            const double k=curvature(station+.5*dt*v);
            const double sd=(v*std::cos(h)-lat*std::sin(h))/std::max(.45,1-k*e);
            const double dh=dt*(yaw-k*sd), hm=h+.5*dh;
            const double de=v*std::sin(hm)+lat*std::cos(hm);
            e+=dt*de;h+=dh;station+=dt*sd;
            const double curvatureWeight=1.+arcWeight*std::min(1.,k*k/(.18*.18));
            total+=weight*(spec[4]*curvatureWeight*e*e+spec[5]*h*h+spec[6]*de*de+spec[7]*(next-u)*(next-u));
            weight*=spec[3];old=delta;delta+=diff;u=next;
        }
        return total;
    }
    double cost(const Plan& seq) const {
        if(uncertainty==0.) return scenario(seq,0.);
        const double low=scenario(seq,-1.), high=scenario(seq,1.);
        return .25*(low+high)+.5*std::max(low,high);
    }
};
}

extern "C" void mexFunction(int nlhs,mxArray *out[],int nrhs,const mxArray *in[]) {
    if(nrhs!=9||nlhs!=2) mexErrMsgIdAndTxt("Omega:ForecastInterface","Expected nine arrays and two outputs.");
    size_t sizes[9]={5,6,3,8,1,H,0,H,2};
    for(int i=0;i<9;i++) if(!mxIsDouble(in[i])||mxIsComplex(in[i])||(i!=6&&mxGetNumberOfElements(in[i])!=sizes[i]))
        mexErrMsgIdAndTxt("Omega:ForecastInput","Unexpected planner argument.");
    const int np=static_cast<int>(mxGetNumberOfElements(in[6]));if(np<2)mexErrMsgIdAndTxt("Omega:Preview","Incomplete preview.");
    const double *x=mxGetPr(in[0]),*body=mxGetPr(in[1]),*ax=mxGetPr(in[2]),*spec=mxGetPr(in[3]),*opt=mxGetPr(in[8]);
    const double v=clamp(mxGetScalar(in[4]),.4,4.);
    ForecastModel model{{x,body,spec,mxGetPr(in[6]),ax[0],ax[1],v,v*spec[0],np},mxGetPr(in[7]),ax,opt[0],opt[1]};
    Plan warm,best;std::copy_n(mxGetPr(in[5]),H,warm.begin());double initial,cost;
    improve(model,warm,best,initial,cost);
    out[0]=mxCreateDoubleMatrix(H,1,mxREAL);std::copy(best.begin(),best.end(),mxGetPr(out[0]));
    out[1]=mxCreateDoubleMatrix(1,2,mxREAL);mxGetPr(out[1])[0]=initial;mxGetPr(out[1])[1]=cost;
}
