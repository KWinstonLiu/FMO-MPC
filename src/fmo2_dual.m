function fmo2_dual(plant,step)
% FMO2_DUAL  Populate an empty subsystem with the VDB 3DOF Dual Track plant.
% Input [a_cmd, omega_delta], output [X Y psi vx vy r delta], both at 50 ms.
% The stock VDB mass, wheelbase and track are independent of the MPC model.
% https://www.mathworks.com/help/releases/R2024b/vdynblks/ref/vehiclebody3dof.html
validateattributes(step,{'double'},{'scalar','real','finite','positive','<=',0.05});
assert(abs(0.05/step-round(0.05/step))<1e-9,'The body step must divide 50 ms.');
plant = char(plant);
assert(strcmp(get_param(plant,'BlockType'),'SubSystem'),'Plant should be a subsystem.');
assert(isscalar(find_system(plant,'SearchDepth',1,'Type','Block')),'Expected an empty subsystem.');
load_system('simulink');
load_system('vehdynlibeom');
assert(startsWith(get_param('vehdynlibeom','FileName'),[matlabroot filesep],'IgnoreCase',true), ...
    'Vehicle Body library is shadowed outside MATLAB.');
body = [plant '/Vehicle Body 3DOF Dual Track'];
add_block('vehdynlibeom/Vehicle Body 3DOF Dual Track',body, ...
    'Position',[795 118 955 367],'BackgroundColor','lightBlue');
set_param(body,'trackMode','Dual','inputMode','External longitudinal forces');
set_param(body,'frontSteerMode','on','htchFMode','off','htchMMode','off');
% Native frame is forward-right-down. A left-positive lateral offset of
% -0.25 m is +0.25 m in VDB. Fixed initial values are on the vehicle mask.
set_param(body,'X_o','0','Y_o','0.25','psi_o','0','xdot_o','10','ydot_o','0','r_o','0');
mass = str2double(get_param(body,'m'));
a = str2double(get_param(body,'a'));
b = str2double(get_param(body,'b'));
width = sscanf(regexprep(get_param(body,'w'),'[\[\],;]',' '),'%f');
assert(numel(width)==2 && all(isfinite([mass a b width'])) && ...
    all([mass a b width']>0),'Cannot resolve native vehicle mass and geometry.');
L = a+b;
k = width(1)/(2*L);
% Wheel force fractions follow static normal loads. Positive is traction.
% Steering geometry and force distribution both use the VDB block values.
h = num2str(step,17);
add('Inport','u',[25 220 55 240],'PortDimensions','2','SampleTime','0.05');
add('Saturate','Command limits',[86 208 134 252], ...
    'UpperLimit','[2.5 pi/6]','LowerLimit','[-3 -pi/6]');
add('ZeroOrderHold','Hold command',[166 210 207 250],'SampleTime',h);
add('Demux','Actuators',[242 126 248 334],'Outputs','2');
add('DiscreteIntegrator','Steering state',[302 125 377 176], ...
    'IntegratorMethod','Integration: Forward Euler','SampleTime',h, ...
    'InitialCondition','0','LimitOutput','on','UpperSaturationLimit','pi/6', ...
    'LowerSaturationLimit','-pi/6','BackgroundColor','lightBlue');
% Forward Euler integrates the held rate exactly between clock ticks.
% Since WhlAngF is imposed directly, the integrator state is the actual
% equivalent axle angle. The two native wheel angles can be checked on Info.
add('Fcn','Ackermann FL',[442 70 645 108], ...
    'Expr',sprintf('-atan(tan(u)/(1-%.17g*tan(u)))',k));
add('Fcn','Ackermann FR',[442 158 645 196], ...
    'Expr',sprintf('-atan(tan(u)/(1+%.17g*tan(u)))',k));
add('Mux','Front pair',[688 80 693 186],'Inputs','2');
add('Mux','Left and right',[407 278 412 330],'Inputs','2');
add('Gain','Front force per tire',[527 251 636 292],'Gain',num2str(mass*b/(2*L),17));
add('Gain','Rear force per tire',[527 335 636 376],'Gain',num2str(mass*a/(2*L),17));
wire('u/1','Command limits/1');
wire('Command limits/1','Hold command/1');
wire('Hold command/1','Actuators/1');
wire('Actuators/2','Steering state/1');
wire('Steering state/1','Ackermann FL/1');
wire('Steering state/1','Ackermann FR/1');
wire('Ackermann FL/1','Front pair/1');
wire('Ackermann FR/1','Front pair/2');
wire('Actuators/1','Left and right/1');
wire('Actuators/1','Left and right/2');
wire('Left and right/1','Front force per tire/1');
wire('Left and right/1','Rear force per tire/1');
wire('Front pair/1','Vehicle Body 3DOF Dual Track/1');
wire('Front force per tire/1','Vehicle Body 3DOF Dual Track/2');
wire('Rear force per tire/1','Vehicle Body 3DOF Dual Track/3');

add('BusSelector','CG position',[1024 57 1030 119], ...
    'OutputSignals','InertFrm.Cg.Disp.X,InertFrm.Cg.Disp.Y');
add('Terminator','Front loads',[1008 302 1028 322]);
add('Terminator','Rear loads',[1008 337 1028 357]);
add('Mux','Native states',[1135 70 1141 422],'Inputs','7');
add('Gain','Right to left',[1186 215 1270 277], ...
    'Gain','[1 -1 -1 1 -1 -1 1]','Multiplication','Element-wise(K.*u)');
add('ZeroOrderHold','Controller clock',[1315 226 1363 266], ...
    'SampleTime','0.05','BackgroundColor','lightBlue');
add('Outport','x',[1418 236 1448 256]);
wire('Vehicle Body 3DOF Dual Track/1','CG position/1');
wire('CG position/1','Native states/1');
wire('CG position/2','Native states/2');
wire('Vehicle Body 3DOF Dual Track/4','Native states/3');
wire('Vehicle Body 3DOF Dual Track/2','Native states/4');
wire('Vehicle Body 3DOF Dual Track/3','Native states/5');
wire('Vehicle Body 3DOF Dual Track/5','Native states/6');
wire('Vehicle Body 3DOF Dual Track/6','Front loads/1');
wire('Vehicle Body 3DOF Dual Track/7','Rear loads/1');
wire('Steering state/1','Native states/7');
wire('Native states/1','Right to left/1');
wire('Right to left/1','Controller clock/1');
wire('Controller clock/1','x/1');

    function add(kind,name,pos,varargin)
        add_block(['built-in/' kind],[plant '/' name],'Position',pos,varargin{:});
    end
    function wire(from,to)
        add_line(plant,from,to,'autorouting','on');
    end
end
