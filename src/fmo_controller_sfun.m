function fmo_controller_sfun(block)
% Controller with per-instance same-hit cache.
% In: state[7], timed reference[148], guess[40]. Out: u[2], guess[40], log[251].
d = fmo_layout();
fmo_ports(block,[7 148 40],[2 40 d.width],true);
block.RegBlockMethod('PostPropagationSetup',@work);
block.RegBlockMethod('Start',@startRun);
block.RegBlockMethod('Outputs',@outputs);
end

function work(block)
d = fmo_layout();
names = {'lastSample','snapshot','command','nextGuess','record'};
width = [1 194 2 40 d.width];
block.NumDworks = numel(names);
for j = 1:numel(names)
    block.Dwork(j).Name = names{j};
    block.Dwork(j).Dimensions = width(j);
    block.Dwork(j).DatatypeID = 0;
    block.Dwork(j).Complexity = 'Real';
    block.Dwork(j).UsedAsDiscState = false;
end
end

function startRun(block)
block.Dwork(1).Data = -1;
for j = 2:5
    block.Dwork(j).Data = zeros(block.Dwork(j).Dimensions,1);
end
end

function outputs(block)
wrap = tic;
k = fmo_sample(block.CurrentTime);
x = block.InputPort(1).Data;
ref = block.InputPort(2).Data;
warm = block.InputPort(3).Data;
x = x(:); ref = ref(:); warm = warm(:);
snapshot = [x;ref(1:147);warm];
d = fmo_layout();
last = block.Dwork(1).Data;
previous = block.Dwork(2).Data;
if k == last
    assert(isequal(snapshot,previous(:)),'Inputs changed at the same sample. Inspect feedback paths.');
    block.OutputPort(1).Data = block.Dwork(3).Data;
    block.OutputPort(2).Data = block.Dwork(4).Data;
    block.OutputPort(3).Data = block.Dwork(5).Data;
    return
end
assert(k == last+1,'Controller skipped a sample.');
c = fmo_prepare();
stored = block.Dwork(5).Data;
[u,next,record] = fmo_frame(c,k,x,ref,warm,stored(d.calls));
block.OutputPort(1).Data = u;
block.OutputPort(2).Data = next;
block.Dwork(2).Data = snapshot;
block.Dwork(3).Data = u;
block.Dwork(4).Data = next;
if k < c.K
    record(d.wrapperTime) = toc(wrap);
    record(d.wrapperMiss) = double(record(d.wrapperTime)>c.mpc.Ts);
end
block.Dwork(5).Data = record;
block.Dwork(1).Data = k;
block.OutputPort(3).Data = record;
end
