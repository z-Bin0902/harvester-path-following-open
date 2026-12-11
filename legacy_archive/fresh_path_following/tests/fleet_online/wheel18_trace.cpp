// Read-only command replay using the same dynamics and integration step as training.
#define mexFunction fleet_wheel_main
#include "wheel18.cpp"
#undef mexFunction
extern "C" void mexFunction(int n,mxArray* out[],int k,const mxArray* in[]){
    if(n!=2||k!=4)mexErrMsgIdAndTxt("fleet:replay","Expected state, input, vehicle, load.");
    State x;std::copy_n(mxGetPr(in[0]),18,x.begin());Plant p(mxGetPr(in[2]),mxGetPr(in[1]),mxGetScalar(in[3]));
    const double h=.2/100,off=4-p.lr;Echo d;
    out[1]=mxCreateDoubleMatrix(3,20,mxREAL);double* trace=mxGetPr(out[1]);
    for(int i=0;i<100;i++){
        auto a=deriv(x,p,d);State mid;for(int j=0;j<18;j++)mid[j]=x[j]+.5*h*a[j];auto b=deriv(mid,p,d);
        if(!d.valid)mexErrMsgIdAndTxt("fleet:replay","Unaccepted wheel state during replay.");
        for(int j=0;j<18;j++)x[j]+=h*b[j];project(x);
        if(i%5==4){int j=3*(i/5);trace[j]=x[0]+off*std::cos(x[2]);trace[j+1]=x[1]+off*std::sin(x[2]);trace[j+2]=x[2];}
    }
    out[0]=col(x);
}
