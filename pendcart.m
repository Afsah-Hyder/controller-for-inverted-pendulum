function dx = pendcart(x,m,M,l,g,b,u)
% State: x = [cart position; cart velocity; phi; angular velocity]
% phi = 0 upright; positive phi leans left.
% g is the positive gravity magnitude, e.g. 9.81.

Sphi = sin(x(3));
Cphi = cos(x(3));
Delta = M + m*Sphi^2;

dx = zeros(4,1);

dx(1) = x(2);
dx(2) = (u - b*x(2)- m*l*x(4)^2*Sphi + m*g*Sphi*Cphi)/Delta;
dx(3) = x(4);
dx(4) = ((u - b*x(2))*Cphi- m*l*x(4)^2*Sphi*Cphi+ (M+m)*g*Sphi)/(l*Delta);

end
