function [result,stats] = Stage_I(mode,showPlot)
%STAGE_I Track a 60 m arc with the nonlinear four-wheel prediction model.
%   r = Stage_I()                MATLAB closed loop with a tracking plot
%   r = Stage_I('matlab',false)  Run without creating a figure
%   r = Stage_I('simulink')      Build and run the 20 Hz Simulink loop
if nargin < 1, mode = 'matlab'; end
if nargin < 2, showPlot = true; end
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'src'),'-begin');
mode = validatestring(mode,{'matlab','simulink'});
c = fmo_prepare();
if strcmp(mode,'matlab')
    [t,raw] = simulate(c);
    origin = 'MATLAB RK4';
else
    mdl = build_stage1();
    assert(strcmp(get_param(mdl,'SimulationStatus'),'stopped'),'Stop the existing simulation first.');
    in = Simulink.SimulationInput(mdl);
    out = sim(in);
    raw = out.get('fmoLog');
    t = out.get('tout');
    origin = 'Simulink Normal';
end
[result,stats] = fmo_unpack(c,t,raw);
result.performance = stats;
result.origin = origin;
result.plant = 'Four-wheel';
fmo_summary(result,showPlot);
end

function [t,raw] = simulate(c)
% Use the same preview, shift, control and monitor code as the Simulink path.
t = (0:c.K)'*c.mpc.Ts;
d = fmo_layout();
raw = zeros(c.K+1,d.logWidth);
x = c.x0;
warm = zeros(c.mpc.nu*c.mpc.N,1);
calls = 0;
for k = 0:c.K
    ref = fmo_reference(k);
    clock = tic;
    [u,warm,record] = fmo_frame(c,k,x,ref,warm,calls);
    calls = record(d.calls);
    if k < c.K
        record(d.wrapperTime) = toc(clock);
        record(d.wrapperMiss) = double(record(d.wrapperTime)>c.mpc.Ts);
    end
    raw(k+1,:) = [x;ref;u;record].';
    if k < c.K
        x = c.plantDT(x,u);
    end
end
end
