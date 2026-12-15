function fmo_plant_sfun(block)
% Non-direct-feedthrough nonlinear vehicle.
% Ports: command[2] in, measured state[7] out. Internal state: x and advance count.
fmo_ports(block,2,7,false);
block.RegBlockMethod('PostPropagationSetup',@work);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@advance);
end

function work(block)
block.NumDworks = 2;
names = {'vehicleState','advances'};
width = [7 1];
for j=1:2
    block.Dwork(j).Name = names{j};
    block.Dwork(j).Dimensions = width(j);
    block.Dwork(j).DatatypeID = 0;
    block.Dwork(j).Complexity = 'Real';
    block.Dwork(j).UsedAsDiscState = true;
end
end

function initialize(block)
c = fmo_prepare();
block.Dwork(1).Data = c.x0;
block.Dwork(2).Data = 0;
end

function outputs(block)
k = fmo_sample(block.CurrentTime);
assert(block.Dwork(2).Data == k,'Plant advance count mismatch at sample %d.',k);
block.OutputPort(1).Data = block.Dwork(1).Data;
end

function advance(block)
k = fmo_sample(block.CurrentTime);
if k==60, return; end
assert(block.Dwork(2).Data == k,'Repeated or skipped plant update.');
c = fmo_prepare();
state = block.Dwork(1).Data;
command = block.InputPort(1).Data;
xNext = c.plantDT(state(:),command(:));
assert(all(isfinite(xNext)),'Nonfinite vehicle state at sample %d.',k+1);
block.Dwork(1).Data = xNext;
block.Dwork(2).Data = k+1;
end
