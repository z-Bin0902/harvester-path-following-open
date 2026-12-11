function [Ad,Bd,wd] = controller_prediction_linearize(x,u,kappa,theta,vx,nom,ccfg)
%CONTROLLER_PREDICTION_LINEARIZE Local affine approximation of the RK4 map.
% The QP approximates the discrete nonlinear model, not expm of an
% unsaturated continuous actuator. At saturation kinks central differences
% give a symmetric local slope; this is an RTI approximation, not an exact NLP.
% The state dimension follows x (five, or six with the opt-in second-order
% actuator).
x = x(:);
h = 1e-6;
n = numel(x);
Ad = zeros(n);
for j = 1:n
    e = zeros(n,1); e(j) = h;
    Ad(:,j) = (controller_prediction_step(x+e,u,kappa,theta,vx,nom,ccfg) - ...
        controller_prediction_step(x-e,u,kappa,theta,vx,nom,ccfg))/(2*h);
end
Bd = (controller_prediction_step(x,u+h,kappa,theta,vx,nom,ccfg) - ...
    controller_prediction_step(x,u-h,kappa,theta,vx,nom,ccfg))/(2*h);
f0 = controller_prediction_step(x,u,kappa,theta,vx,nom,ccfg);
wd = f0-Ad*x-Bd*u;
end
