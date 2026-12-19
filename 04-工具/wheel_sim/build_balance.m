function build_balance(out,root,mdl)
% Generate a self-contained nominal model, with a fixed discrete sample time.
if nargin<3, mdl='DM_WheelBalance_120'; end
if bdIsLoaded(mdl), error('Close the existing %s model before rebuilding.',mdl); end
load_system('simulink');
filename=fullfile(root,[mdl '.slx']);
mdl=[mdl '_build'];
handle=new_system(mdl);
clean=onCleanup(@() close_system(handle,0));
set_param(mdl,'Solver','FixedStepDiscrete','FixedStep',num2str(out.p.dt,17), ...
    'StopTime',num2str(out.t(end)),'ReturnWorkspaceOutputs','on');
add_block('simulink/Discrete/Unit Delay',[mdl '/State'], ...
    'InitialCondition',mat2str(out.init,17),'SampleTime',num2str(out.p.dt,17), ...
    'Position',[75 120 140 175],'BackgroundColor','lightBlue');
add_block('simulink/Math Operations/Gain',[mdl '/LQR'], ...
    'Gain',mat2str(-out.K,17),'Multiplication','Matrix(K*u)', ...
    'Position',[230 115 335 180],'BackgroundColor','lightBlue');
add_block('simulink/Discontinuities/Saturation',[mdl '/Limits'], ...
    'UpperLimit',mat2str(out.p.limit),'LowerLimit',mat2str(-out.p.limit), ...
    'Position',[392 123 449 171],'BackgroundColor','yellow');
block=[mdl '/Nonlinear plant'];
add_block('simulink/User-Defined Functions/MATLAB Function',block,'Position',[540 70 726 220]);
rt=sfroot; chart=rt.find('-isa','Stateflow.EMChart','Path',block);
chart.Script=fileread(fullfile(root,'wheel_step.m'));
add_block('simulink/Sources/Constant',[mdl '/Parameters'], ...
    'Value',mat2str(out.c,17),'Position',[392 245 451 278]);
add_block('simulink/Sinks/To Workspace',[mdl '/Record'], ...
    'VariableName','stateLog','SaveFormat','Timeseries','Position',[328 18 453 49]);
add_block('simulink/Sinks/Scope',[mdl '/States'],'Position',[232 20 273 55]);
add_block('simulink/Sinks/Scope',[mdl '/Torques'],'Position',[476 316 517 354]);
src={'State/1','LQR/1','Limits/1','State/1','Parameters/1','Nonlinear plant/1','State/1','State/1','Limits/1'};
dst={'LQR/1','Limits/1','Nonlinear plant/2','Nonlinear plant/1','Nonlinear plant/3','State/1','Record/1','States/1','Torques/1'};
for i=1:numel(src), add_line(mdl,src{i},dst{i},'autorouting','on'); end
set_param(mdl,'ZoomFactor','FitSystem');
test=sim(mdl);
actual=squeeze(test.stateLog.Data);
if size(actual,1)==6, actual=actual'; end
err=max(abs(actual-out.X),[],'all');
fprintf('Simulink max absolute state error %.5g\n',err);
assert(err<1e-8);
save_system(mdl,filename);
end
