function [u,v] = pflcontrol(y,m,M,l,g,b,K,yref)

% State error
e = y-yref;

% LQR or pole-placement virtual control
v = -K*e;

% Current nonlinear quantities
Sphi = sin(y(3));
Cphi = cos(y(3));

Delta = M + m*Sphi^2;

% Exact collocated partial feedback-linearization law
u = Delta*v ...
    + b*y(2) ...
    + m*l*Sphi*y(4)^2 ...
    - m*g*Sphi*Cphi;

end