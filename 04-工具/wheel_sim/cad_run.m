function sim = cad_run(withSimulink)
% Run the measured CAD posture through the existing fixed-length balance model.
if nargin<1, withSimulink=false; end
root=fileparts(mfilename('fullpath'));
p=robot_params();
ref=readmatrix(fullfile(root,'cad_axes.csv'));
lens=vecnorm(diff(ref([1:5 1],:)),2,2)';
assert(max(abs(lens-p.raw.links))<1e-5,'CAD dimensions differ from dynamics.');
d=norm(ref(3,:))/1000;
theta0=atan2(-ref(3,1),-ref(3,2));
s=load(fullfile(root,'results','balance.mat'),'coeff','out');
assert(isequal(s.out.p,p),'Regenerate the controller with run_balance before using the CAD pose.');
K=reshape(s.coeff*[d^3;d^2;d;1],6,2)';
c=leg_model(p,d);
t=(0:p.dt:6)';
x=[theta0;0;0;0;0;0];
X=zeros(numel(t),6);U=zeros(numel(t),2);J=zeros(numel(t),5,2);
for i=1:numel(t)
    u=max(-p.limit,min(p.limit,-K*x));
    X(i,:)=x'; U(i,:)=u';
    x=wheel_step(x,u,c);
end
% World coordinates in mm, CAD +Y up, C starts at horizontal position zero.
J(:,3,1)=1000*X(:,3); J(:,3,2)=1000*p.R;
hip=squeeze(J(:,3,:))+1000*d*[sin(X(:,1)),cos(X(:,1))];
e=p.raw.links(5)/2*[cos(X(:,5)),sin(X(:,5))];
J(:,1,:)=hip-e; J(:,5,:)=hip+e;
for a=[1,5]
    base=squeeze(J(:,a,:));
    v=squeeze(J(:,3,:))-base;
    r=vecnorm(v,2,2);
    along=(r.^2+lens(1)^2-lens(2)^2)./(2*r);
    assert(all(abs(along)<lens(1)),'Linkage cannot reach a commanded pose.');
    perp=sqrt(lens(1)^2-along.^2);
    side=sign(a-3);
    J(:,a-side,:)=base+v.*(along./r)+side*[-v(:,2),v(:,1)].*(perp./r);
end
err=max(abs(squeeze(J(1,:,:))-hip(1,:)-ref),[],'all');
dist=sqrt(sum(diff(J(:,[1:5 1],:),1,2).^2,3));
closure=max(abs(dist-lens),[],'all');
assert(err<1e-5 && closure<1e-5);
bad=find(any(abs(X(:,[1 5]))>deg2rad(.5),2),1,'last');
assert(bad<numel(t) && all(isfinite(X),'all'));
settle=t(bad+1);
fprintf('CAD start %.6f mm, theta %.5f deg. Pose error %.3g mm. Closure %.3g mm\n',d*1000,rad2deg(theta0),err,closure);
fprintf('Settled %.3f s, peak abs x %.3f mm, final x %.4g mm. Peak torques %.5f %.5f Nm\n',settle,1000*max(abs(X(:,3))),1000*X(end,3),max(abs(U)));
assert(settle<=5 && max(abs(X(end,[1 5])))<deg2rad(.1) && max(abs(X(end,[3 4])))<.01);
sim=struct('ref',ref,'J',J,'X',X,'U',U,'t',t,'d',d,'K',K,'p',p,'settle',settle);
sim.init=X(1,:)'; sim.c=c;
labels={'s','theta_rad','omega_rad_s','x_m','velocity_m_s','phi_rad','pitch_rate_rad_s','T_Nm','Tp_Nm','Ax','Bx','Cx','Dx','Ex','Ay','By','Cy','Dy','Ey'};
writetable(array2table([t X U J(:,:,1) J(:,:,2)],'VariableNames',labels),fullfile(root,'results','cad_pose.csv'));
if withSimulink, build_balance(sim,root,'DM_WheelBalance_CAD'); end
end
