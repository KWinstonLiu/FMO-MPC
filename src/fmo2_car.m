function fmo2_car(mdl)
% Adapt a working copy of the R2024b DLC reference application.
% Keep the controllers for the engine, brakes, differential and transmission.
% Remove the original closed-loop driver and the scenario/rendering branches.
set_param(mdl,'SimulationMode','normal','ModelReferenceSimulationModeOverride','all-normal');
% The stock PRNDL controller starts in neutral. At 10 m/s we
% use the supplied direct-gear variant with an explicitly initialized gear.
set_param([mdl '/Controllers/Transmission Controller'],'LabelModeActiveChoice','1');
blocks=find_system(mdl,'SearchDepth',1,'Type','Block');
for ix=1:numel(blocks)
    handles=get_param(blocks{ix},'LineHandles');
    lines=handles.Outport;
    for line=reshape(lines(lines~=-1),1,[]),delete_line(line);end
end
keep={'Passenger Vehicle','Environment','Controllers','Sensors'};
blocks=find_system(mdl,'SearchDepth',1,'Type','Block');
for k=1:numel(blocks)
    if ~ismember(get_param(blocks{k},'Name'),keep)
        delete_block(blocks{k});
    end
end
set_param([mdl '/Passenger Vehicle'],'Position',[788 153 1038 409]);
set_param([mdl '/Controllers'],'Position',[537 267 654 343]);
set_param([mdl '/Sensors'],'Position',[1115 312 1225 431]);
set_param([mdl '/Environment'],'Position',[531 427 660 515]);
fmo2_loop(mdl,[65 135 216 245]);
add('BusSelector','Vehicle data',[1280 45 1287 567], ...
    'OutputSignals',strjoin({'Body.InertFrm.Cg.Disp.X','Body.InertFrm.Cg.Disp.Y', ...
    'Body.InertFrm.Cg.Ang.psi','Body.BdyFrm.Cg.Vel.xdot','Body.BdyFrm.Cg.Vel.ydot', ...
    'Body.BdyFrm.Cg.AngVel.r','Driveline.WhlAng','Wheels.TireFrame.Omega', ...
    'Wheels.TireFrame.Kappa','Driveline.BrkPrs','Driveline.Gear','Driveline.EngSpd'},','));
add('Mux','Measured data',[1360 48 1365 567],'Inputs','12');
% Vector in order: six native states, 4 wheel angles, 4 speeds, 4 slips,
% 4 brake pressures, transmission gear and engine speed.
add('DataTypeConversion','Gear to double',[1300 480 1340 504],'OutDataTypeStr','double');
for j=1:12
    if j==11
        wire('Vehicle data/11','Gear to double/1');
        wire('Gear to double/1','Measured data/11');
    else
        wire(sprintf('Vehicle data/%d',j),sprintf('Measured data/%d',j));
    end
end
add('ZeroOrderHold','Sense at 200 Hz',[1405 285 1477 335],'SampleTime','0.005');
add('Demux','Split',[1514 90 1519 508],'Outputs','[6 4 14]');
add('Gain','Frame conversion',[1570 115 1660 160], ...
    'Gain','[1 -1 -1 1 -1 -1]','Multiplication','Element-wise(K.*u)');
% A positive VDB wheel angle turns right. Invert the two Ackermann angles
% independently and average the tangent estimates. No division by tan(0).
k=1.922/(2*(1.515+1.504));
expr=sprintf('atan(0.5*(-tan(u[1])/(1-%.17g*tan(u[1]))-tan(u[2])/(1+%.17g*tan(u[2]))))',k,k);
add('Fcn','Road wheel angle',[1571 272 1671 318],'Expr',expr);
add('Terminator','Other data',[1565 417 1585 437]);
add('Mux','State',[1720 113 1726 306],'Inputs','2');
add('ZeroOrderHold','Sample at 20 Hz',[1780 184 1850 236],'SampleTime','0.05');
add('Goto','Send state',[1900 191 1975 229],'GotoTag','FMO2_X');
add('From','Feedback',[ -61 173  8 207],'GotoTag','FMO2_X');
add('Fcn','Speed',[1576 581 1656 615],'Expr','u[4]');
add('Goto','Forward speed',[1718 580 1790 616],'GotoTag','FMO2_V');
add('From','Vehicle speed',[129 346 204 380],'GotoTag','FMO2_V');
s=fmo_library('User-Defined Functions','Level-2 MATLAB S-Function');
add_block(s,[mdl '/Actuator adapter'],'FunctionName','fmo2_actuator','Position',[298 123 424 257], ...
    'BackgroundColor','lightBlue');
add('Demux','Commands',[465 77 470 235],'Outputs','[1 1 1 1 2]');
add('Terminator','Target log branch',[515 209 535 229]);
add('BusCreator','Driver',[655 79 661 187],'Inputs','4');
fn={'SteerCmd','AccelCmd','DecelCmd','GearCmd'};
for j=1:4
    h=wire(sprintf('Commands/%d',j),sprintf('Driver/%d',j));
    set_param(h,'Name',fn{j});
end
wire('Commands/5','Target log branch/1');
wire('Driver/1','Passenger Vehicle/1');
wire('Passenger Vehicle/1','Sensors/1');
wire('Environment/1','Sensors/2');
wire('Controllers/1','Sensors/3');
wire('Sensors/1','Controllers/1');
wire('Controllers/1','Passenger Vehicle/2');
wire('Environment/1','Passenger Vehicle/3');
wire('Passenger Vehicle/1','Environment/1');
wire('Passenger Vehicle/1','Vehicle data/1');
wire('Measured data/1','Sense at 200 Hz/1');
wire('Sense at 200 Hz/1','Split/1');
wire('Split/1','Frame conversion/1');
wire('Split/2','Road wheel angle/1');
wire('Split/3','Other data/1');
wire('Frame conversion/1','State/1');
wire('Road wheel angle/1','State/2');
wire('State/1','Sample at 20 Hz/1');
wire('Sample at 20 Hz/1','Send state/1');
wire('Sense at 200 Hz/1','Speed/1');
wire('Speed/1','Forward speed/1');
wire('Feedback/1','MPC/1');
wire('MPC/1','Actuator adapter/1');
wire('Vehicle speed/1','Actuator adapter/2');
wire('Actuator adapter/1','Commands/1');
toLog('Car telemetry','fmoCar','Sense at 200 Hz/1',[1500 660 1640 700]);
toLog('Driver telemetry','fmoDriver','Actuator adapter/1',[300 36 425 68]);
    function add(kind,name,pos,varargin)
        add_block(['built-in/' kind],[mdl '/' name],'Position',pos,varargin{:});
    end
    function l=wire(a,b)
        l=add_line(mdl,a,b,'autorouting','on');
    end
    function toLog(name,var,from,pos)
        add_block('simulink/Sinks/To Workspace',[mdl '/' name],'VariableName',var, ...
            'SaveFormat','Timeseries','MaxDataPoints','inf','SampleTime','0.005','Position',pos);
        wire(from,[name '/1']);
    end
end
