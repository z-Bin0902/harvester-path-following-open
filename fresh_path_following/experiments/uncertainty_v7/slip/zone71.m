function field=zone71(label)
% Simulation driver only. Coefficients in the same order as dualtrack_step.
switch label
    case 'A',field=[.70;.72;.45;.032;0;0;200;.02];
    case 'B',field=[.29;.21;.23;.105;0;0;2100;.10];
    case 'C',field=[.70;.72;.18;.032;0;0;200;.02];
    case 'H',field=zone('A');field(7)=2100;
    case 'S',field=zone('B');field(7)=200;
    otherwise,error('Invalid domain');
end
end
