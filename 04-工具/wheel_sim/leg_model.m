function [c,geo,vmc] = leg_model(p,d)
% Symmetric outward elbows. O=(0,0), A=(-e,0), E=(e,0), C=(0,d).
l = p.raw.links/1000;
assert(l(1)==l(4) && l(2)==l(3));
u=l(1); v=l(2); e=l(5)/2;
assert(d>=p.raw.leg(1)/1000-1e-12 && d<=p.raw.leg(3)/1000+1e-12);
r=hypot(e,d);
assert(abs(u-v)<r && r<u+v,'Unreachable OC');
q=atan2(d,e)+acos((u^2+r^2-v^2)/(2*u*r));
A=[-e 0]; E=[e 0]; B=A+u*[cos(q) sin(q)]; D=[-B(1) B(2)];
C=[0 d];
% Independent forward closure and Cartesian Jacobian, via rod constraints.
Cf=[0 B(2)+sqrt(v^2-B(1)^2)];
assert(norm(Cf-C)<1e-10 && B(1)<0 && B(2)<d);
H=[C-B; C-D];
P=[0 1;-1 0];
J=H\diag([dot(C-B,(B-A)*P),dot(C-D,(D-E)*P)]);
assert(abs(det(J))>1e-9);
% Uniform line density on all four rods, locked at the selected OC.
centres=[(A+B)/2;(B+C)/2];
w=[u v]/(u+v);
a=d-w*centres(:,2);
Ip=p.mp*w*([u;v].^2/12 + centres(:,1).^2 + (centres(:,2)-d+a).^2);
% x + d*sin(theta) - h*sin(phi) gives the body COM forward position.
% In order: I_theta, total translational mass, I_phi, b, Mh, Mdh, R, g, dt
c=[Ip+p.mp*a^2+p.M*d^2; p.mw+p.mp+p.M+p.Iw/p.R^2; p.Im+p.M*p.h^2; ...
   p.mp*a+p.M*d; p.M*p.h; p.M*d*p.h; p.R; p.g; p.dt];
geo=[rad2deg(q) 180-rad2deg(q) B*1000 a*1000 Ip cond(J) norm(Cf-C)*1000];
if nargout>2
    % VMC at centered C: [length; polar angle] rates per joint rate.
    G=[J(2,:);-J(1,:)/d];
    joint=[q;pi-q];
    delta=1e-6; dq=eye(2)*delta;
    check=zeros(2);
    for k=1:2
        check(:,k)=(forward(joint+dq(:,k),e,u,v)-forward(joint-dq(:,k),e,u,v))/(2*delta);
    end
    diffG=max(abs(check-G),[],'all');
    assert(diffG<1e-7);
    % Static vertical reaction excludes wheel weight carried directly by ground.
    dyLeg=u*cos(joint')/4 + v/(2*(u+v))*J(2,:);
    tau=p.g*((p.M+p.mp)*G(1,:)-p.mp*dyLeg);
    vmc=[G(1,:) G(2,:) tau diffG];
end
end

function y=forward(q,e,u,v)
B=[-e;0]+u*[cos(q(1));sin(q(1))];
D=[ e;0]+u*[cos(q(2));sin(q(2))];
r=D-B;
C=(B+D)/2+sqrt(v^2-dot(r,r)/4)*[-r(2);r(1)]/norm(r);
y=[norm(C);atan2(C(2),C(1))];
end
