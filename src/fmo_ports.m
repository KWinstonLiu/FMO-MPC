function fmo_ports(block,inputs,outputs,direct)
% Configure fixed width, real double, discrete ports.
% Inputs: Level-2 block, widths, direct-feedthrough flag. Output: configured block.
block.NumDialogPrms = 0;
block.NumInputPorts = numel(inputs);
block.NumOutputPorts = numel(outputs);
block.SetPreCompPortInfoToDefaults;
for j = 1:numel(inputs)
    block.InputPort(j).Dimensions = inputs(j);
    block.InputPort(j).DatatypeID = 0;
    block.InputPort(j).Complexity = 'Real';
    block.InputPort(j).DirectFeedthrough = direct;
end
for j = 1:numel(outputs)
    block.OutputPort(j).Dimensions = outputs(j);
    block.OutputPort(j).DatatypeID = 0;
    block.OutputPort(j).Complexity = 'Real';
end
block.SampleTimes = [0.05 0];
end
