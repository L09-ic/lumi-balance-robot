function out = run_balance(withSimulink)
% Run from the wheel_sim directory. No hardware I/O.
if nargin<1, withSimulink=true; end
p=robot_params();
root=fileparts(mfilename('fullpath'));
dest=fullfile(root,'results');
if ~isfolder(dest), mkdir(dest); end
mm=(p.raw.leg(1):p.raw.leg(3))';
n=numel(mm);
geom=zeros(n,8); gains=zeros(n,12); poles=zeros(n,1); vmc=zeros(n,7);
for i=1:n
    [c,geom(i,:),vmc(i,:)]=leg_model(p,mm(i)/1000);
    [A,B]=linear_model(c);
    gains(i,:)=reshape(lqr(A,B,p.Q,p.U)',1,12);
end
names={'K11','K12','K13','K14','K15','K16','K21','K22','K23','K24','K25','K26'};
writetable(array2table([mm vmc],'VariableNames',{'OC_mm','dL_A','dL_E','dAngle_A','dAngle_E','static_A_Nm','static_E_Nm','max_diff'}),fullfile(dest,'vmc.csv'));
writetable(array2table([mm geom gains],'VariableNames',[{'OC_mm','qA_deg','qE_deg','Bx_mm','By_mm','a_mm','Ip_kgm2','condJ','closure_mm'},names]),fullfile(dest,'sweep.csv'));
% Fit the 12 entries independently, with OC in metres as in get_k.m.
coeff=zeros(12,4);
for j=1:12, coeff(j,:)=polyfit(mm/1000,gains(:,j),3); end
fit=@(d) reshape(coeff*[d^3;d^2;d;1],6,2)';
writetable(table(names',coeff(:,1),coeff(:,2),coeff(:,3),coeff(:,4), ...
  'VariableNames',{'entry','c3','c2','c1','c0'}),fullfile(dest,'cubic.csv'));
t=(0:p.dt:6)';
cases=deg2rad([0 5; 5 0; -3 5]); % initial leg and body angles
metrics=zeros(n*size(cases,1),10);
for i=1:n
    d=mm(i)/1000;
    [c,~]=leg_model(p,d);
    [A,B]=linear_model(c);
    K=fit(d);
    F=expm([A,B;zeros(2,8)]*p.dt);
    poles(i)=max(abs(eig(F(1:6,1:6)-F(1:6,7:8)*K)));
    for j=1:size(cases,1)
        init=[cases(j,1);0;0;0;cases(j,2);0];
        [X,U]=rollout(init,K,c,p.limit,t);
        k=find(any(abs(X(:,[1 5]))>deg2rad(.5),2),1,'last');
        settle=Inf;
        if isempty(k), settle=0; elseif k<numel(t), settle=t(k+1); end
        ok=settle<=5 && max(abs(X(end,[1 5])))<deg2rad(.1) && ...
           abs(X(end,3))<.01 && abs(X(end,4))<.01 && all(isfinite(X),'all');
        metrics((i-1)*size(cases,1)+j,:)=[mm(i),rad2deg(cases(j,:)),poles(i), ...
           settle,max(abs(X(:,3)))*1000,max(abs(U)),X(end,3)*1000,ok];
        if mm(i)==p.raw.leg(2) && j==1
            out=struct('p',p,'K',K,'c',c,'init',init,'X',X,'U',U,'t',t);
        end
    end
end
labels={'OC_mm','theta0_deg','phi0_deg','rho','settle_s','peak_x_mm','peak_T_Nm','peak_Tp_Nm','end_x_mm','ok'};
writetable(array2table(metrics,'VariableNames',labels),fullfile(dest,'tests.csv'));
writetable(array2table([t out.X out.U],'VariableNames',{'s','theta','dtheta','x','dx','phi','dphi','T','Tp'}),fullfile(dest,'nominal.csv'));
fprintf('Mass kg [body leg wheel rotating]: '); fprintf('%.8f ',p.massKg); fprintf('\n');
fprintf('Max condJ %.5f, max closure %.3g mm. Max rho %.9f. Pass %d of %d\n',max(geom(:,7)),max(geom(:,8)),max(poles),sum(metrics(:,end)),size(metrics,1));
disp(array2table(metrics(ismember(metrics(:,1),p.raw.leg),:),'VariableNames',labels));
disp(out.K);
save(fullfile(dest,'balance.mat'),'out','geom','mm','coeff','metrics','gains');
assert(all(poles<1) && all(metrics(:,end)==1),'Check run results.');
stress_test(p,fit,cases,t,dest,'sensitivity.csv');
baseline=zeros(12,4); baseK=zeros(n,12);
for i=1:n
    [A,B]=linear_model(leg_model(p,mm(i)/1000));
    baseK(i,:)=reshape(lqr(A,B,p.Q,diag([20 1]))',1,12);
end
for j=1:12, baseline(j,:)=polyfit(mm/1000,baseK(:,j),3); end
baseFit=@(d) reshape(baseline*[d^3;d^2;d;1],6,2)';
stress_test(p,baseFit,cases,t,dest,'reference_weights.csv');
if withSimulink, build_balance(out,root); end
plot_balance(out,metrics,dest);
plot_legs(p,dest);
end

function stress_test(p,fit,cases,t,dest,filename)
% Use the original controller without retuning as plant and latency change.
[d,h,j,delay,k]=ndgrid(p.raw.leg,[-20 0 20],[1 2],[0 2 6 10 16 20],1:size(cases,1));
rows=zeros(numel(d),9);
for i=1:numel(d)
    trial=p;
    trial.h=h(i)/1000;
    trial.Iw=p.Iw*j(i);
    c=leg_model(trial,d(i)/1000);
    K=fit(d(i)/1000);
    x=[cases(k(i),1);0;0;0;cases(k(i),2);0];
    lag=round(delay(i)/1000/p.dt);
    U=zeros(2,numel(t)+lag);
    last=0; peak=0;
    for a=1:numel(t)
        angle=rad2deg(max(abs(x([1 5]))));
        peak=max(peak,angle);
        if angle>.5, last=a; end
        if angle>30 || a==numel(t), break; end
        U(:,a+lag)=max(-p.limit,min(p.limit,-K*x));
        x=wheel_step(x,U(:,a),c);
    end
    settled=Inf;
    if last<numel(t) && a==numel(t), settled=t(last+1); end
    ok=settled<=5 && angle<.1 && abs(x(3))<.01 && abs(x(4))<.01 && all(isfinite(x));
    rows(i,:)=[d(i) h(i) j(i) delay(i) rad2deg(cases(k(i),:)) peak settled ok];
end
labels={'OC_mm','h_mm','Iw_factor','delay_ms','theta0_deg','phi0_deg','peak_angle_deg','settle_s','ok'};
writetable(array2table(rows,'VariableNames',labels),fullfile(dest,filename));
disp(filename);
for ms=unique(delay(:))'
    idx=rows(:,4)==ms;
    fprintf('Sensitivity %g ms: %d / %d passed\n',ms,sum(rows(idx,end)),nnz(idx));
end
end

function [A,B]=linear_model(c)
D=[c(1) c(4) -c(6); c(4) c(2) -c(5); -c(6) -c(5) c(3)];
assert(min(eig(D))>0);
A=zeros(6); B=zeros(6,2);
A(1:2:5,2:2:6)=eye(3);
A(2:2:6,1:2:5)=D\diag([c(4) 0 c(5)]*c(8));
B(2:2:6,:)=D\[-1 1;1/c(7) 0;0 1];
end

function [X,U]=rollout(x,K,c,limit,t)
X=zeros(numel(t),6); U=zeros(numel(t),2);
for k=1:numel(t)
    u=max(-limit,min(limit,-K*x));
    X(k,:)=x'; U(k,:)=u';
    x=wheel_step(x,u,c);
end
end
