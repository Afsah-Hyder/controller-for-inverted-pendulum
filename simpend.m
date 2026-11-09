clear all, close all, clc

m = 0.5;
M = 5;
l = 1;    %Pivot-to-mass distance
g = 9.81;
b = 1;

tspan = 0:.1:30;
y0 = [0; 0; 0;0.5];
[t,y] = ode45(@(t,y)pendcart(y,m,M,l,g,b,0),tspan,y0);

for k=1:length(t)
    drawpend(y(k,:),m,M,l);
end

% function dy = pendcart(y,m,M,L,g,d,u)
