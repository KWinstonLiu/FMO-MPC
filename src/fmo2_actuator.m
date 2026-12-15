function fmo2_actuator(b)
% Discrete driver adapter for the 14-DOF passenger vehicle.
% Input 1: a_cmd and steering rate. Input 2: forward speed. All SI.
% Output: handwheel angle, accelerator, brake, gear request, road target, speed target.
b.NumDialogPrms=0;
b.NumInputPorts=2;b.NumOutputPorts=1;
b.SetPreCompPortInfoToDefaults;
for k=1:2
    b.InputPort(k).Dimensions=3-k;
    b.InputPort(k).DatatypeID=0;
    b.InputPort(k).DirectFeedthrough=false;
    b.InputPort(k).Complexity='Real';
end
b.OutputPort(1).Dimensions=6;b.OutputPort(1).DatatypeID=0;b.OutputPort(1).Complexity='Real';
b.SampleTimes=[0.005 0];
b.RegBlockMethod('PostPropagationSetup',@work);
b.RegBlockMethod('InitializeConditions',@init);
b.RegBlockMethod('Outputs',@emit);
b.RegBlockMethod('Update',@advance);
end
function work(b)
b.NumDworks=1;
b.Dwork(1).Name='actuator';
b.Dwork(1).Dimensions=4;
b.Dwork(1).DatatypeID=0;
b.Dwork(1).Complexity='Real';
b.Dwork(1).UsedAsDiscState=true;
end
function init(b)
b.Dwork(1).Data=[0;10;0.10;0];
end
function emit(b)
z=b.Dwork(1).Data;
b.OutputPort(1).Data=[-18*z(1);z(3);z(4);2;z(1);z(2)];
end
function advance(b)
u=b.InputPort(1).Data;
v=b.InputPort(2).Data;
z=b.Dwork(1).Data;
dt=0.005;
a=clip(u(1),-3,2.5);
omega=clip(u(2),-pi/6,pi/6);
delta=clip(z(1)+dt*omega,-pi/6,pi/6);
% Track the integrated acceleration request through the original drivetrain.
% Bound the speed reference error to avoid accumulating infeasible demand.
vref=clip(z(2)+dt*a,max(0,v-1.5),v+1.5);
effort=0.10+0.11*a+0.44*(vref-v);
throttle=clip(effort,0,1);
brake=0;
if effort < -0.035
    brake=clip(0.115-0.23*effort,0,1);
end
b.Dwork(1).Data=[delta;vref;throttle;brake];
end
function y=clip(x,lo,hi)
y=min(max(x,lo),hi);
end
