function force=wave_force_input(duration,c)
% Same exogenous longitudinal traction variation for every controller in a pair.
if c.force_n==0
    force=[0 0;duration 0];
    return
end
t=0.1*(0:ceil(duration/0.1))';
ramp=(1-cos(pi*min(t/4,1)))/2;
shape=.68*sin((2*pi/16)*t+c.slow_phase)+.32*sin((2*pi/5)*t+c.fast_phase);
force=[t,c.force_n*ramp.*shape];
end
