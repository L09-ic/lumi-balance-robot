function xn = wheel_step(x,u,c)
% Fixed-length nonlinear half-robot. RK4 under a held torque command.
h=c(9);
k1=flow(x,u,c);
k2=flow(x+h/2*k1,u,c);
k3=flow(x+h/2*k2,u,c);
k4=flow(x+h*k3,u,c);
xn=x+(h/6)*(k1+2*k2+2*k3+k4);
end

function v=flow(x,u,c)
% State [theta dtheta x dx phi dphi]', generalized forces [-T+Tp T/R Tp]'.
t=x(1); f=x(5); wt=x(2); wf=x(6);
b=c(4); m=c(5); j=c(6); g=c(8);
D=[c(1), b*cos(t), -j*cos(t+f); ...
   b*cos(t), c(2), -m*cos(f); ...
   -j*cos(t+f), -m*cos(f), c(3)];
force=[-u(1)+u(2)+b*g*sin(t)-j*sin(t+f)*wf^2; ...
       u(1)/c(7)+b*sin(t)*wt^2-m*sin(f)*wf^2; ...
       u(2)+m*g*sin(f)-j*sin(t+f)*wt^2];
acc=D\force;
v=[wt;acc(1);x(4);acc(2);wf;acc(3)];
end
