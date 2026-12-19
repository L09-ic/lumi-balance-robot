function p = robot_params()
% Measurements in mm and g. The rotating subset is included in wheel.
p.raw.links = [90 160 160 90 95];
p.raw.tireOD = 136;
p.raw.track = 265;
p.raw.tireWidth = 27;
p.raw.leg = [92 120 214]; % minimum / nominal / maximum OC
p.raw.box = [215 186 105]; % longitudinal / transverse / vertical
p.raw.com = [0 0]; % forward / up, relative to O
p.raw.total = 4950;
p.raw.body = 3150;
p.raw.legMass = 140;
p.raw.wheel = 830;
p.raw.spin = 580;
r = p.raw;
p.scale = r.total/(r.body + 2*(r.legMass + r.wheel));
p.massKg = [r.body r.legMass r.wheel r.spin]*p.scale/1000;
assert(abs(p.massKg*[1;2;2;0]-r.total/1000)<1e-10 && r.spin<=r.wheel);
assert(r.com(1)==0,'Fore/aft offset requires a new equilibrium.');
p.R = r.tireOD/2000;
p.M = p.massKg(1)/2; % one symmetric half of sprung body
p.mp = p.massKg(2);
p.mw = p.massKg(3);
p.drive = jsondecode(fileread(fullfile(fileparts(mfilename('fullpath')),'drivetrain.json')));
w = p.drive.wheel;
assert(strcmp(w.driver_units,'output_shaft'));
p.gear = w.ratio_numerator/w.ratio_denominator;
stock = w.stock_reference_ratio(1)/w.stock_reference_ratio(2);
p.Iw = 0.5*p.massKg(4)*p.R^2 + w.extra_input_inertia_kg_m2*p.gear^2;
p.Im = p.M*sum((r.box([1 3])/1000).^2)/12;
p.h = r.com(2)/1000;
p.g = 9.81;
p.dt = .002;
p.Q = diag([1 .07 10 5 300 .6]);
p.U = diag([20 16]); % increase the cost of hip torque for delay tolerance
p.limit = [w.stock_reference_output_Nm*p.gear/stock; 2]; % provisional output cap, virtual hip cap
end
