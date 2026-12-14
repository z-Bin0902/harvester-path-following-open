elseif endsWith(mode,"Mass")
    brake=a0*(1-B.mass/B.n);
elseif endsWith(mode,"Spread")
    brake=a0*sqrt(max(0,1-B.mass/B.n));
elseif endsWith(mode,"Union")
    brake=a0*(1-(1-sig)*B.mass/B.n);
elseif endsWith(mode,"Count")
    brake=a0*50/(50+B.mass);
elseif endsWith(mode,"CountMix")
    brake=a0*(1-(1-sig)*B.mass/(50+B.mass));
