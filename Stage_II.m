function [result,folder] = Stage_II(variant,showPlot)
%STAGE_II Run a Vehicle Dynamics Blockset plant with the original predictor.
%   r = Stage_II('14DOF')  Passenger vehicle with pedals and steering wheel
%   r = Stage_II('3DOF')   Dual-track vehicle with individual tire forces
% No Stage I output is needed. Generated models and logs stay local.
if nargin < 1, variant = '14DOF'; end
if nargin < 2, showPlot = true; end
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'src'),'-begin');
variant = string(validatestring(variant,{'14DOF','3DOF'}));
mdl = build_stage2(variant);
c = fmo_prepare();
in = Simulink.SimulationInput(mdl);
in = in.setModelParameter('StartTime','0','StopTime','3','ReturnWorkspaceOutputs','on');
if variant == "14DOF"
    in = in.setModelParameter('ModelReferenceSimulationModeOverride','all-normal');
end
timer = tic;
out = sim(in);
wall = toc(timer);
log = out.get('fmoLog');
t = log.Time(:);
raw = squeeze(log.Data);
if size(raw,1) == 408, raw = raw.'; end
result = fmo2_unpack(c,t,raw);
result.simWallTime = wall;
result.variant = variant;
result.origin = 'Simulink Normal';
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
folder = fullfile(root,'results',[char(variant) '_' stamp]);
mkdir(folder);
if variant == "14DOF"
    result.plant = 'PassVeh14DOF';
    result.actuators = fmo2_telemetry(result,out.get('fmoCar'),out.get('fmoDriver'),folder);
else
    result.plant = 'Vehicle Body 3DOF Dual Track';
end
save(fullfile(folder,'run.mat'),'result','raw','t','-v7');
fmo_summary(result,showPlot);
end
