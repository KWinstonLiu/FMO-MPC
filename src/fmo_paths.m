function root = fmo_paths(needVehicle)
%FMO_PATHS Check the requested Simulink dependencies and prepare output paths.
if nargin == 0, needVehicle = false; end
root = fileparts(fileparts(mfilename('fullpath')));
assert(~isempty(ver('simulink')) && license('test','Simulink'), ...
    'FMO:Simulink','Simulink is required for this mode. Use Stage_I() for MATLAB only.');
if needVehicle
    installed = ver;
    assert(any(strcmp({installed.Name},'Vehicle Dynamics Blockset')) && ...
        license('test','Vehicle_Dynamics_Blockset'), ...
        'FMO:Vehicle','Stage II requires Vehicle Dynamics Blockset. Run verify_fmo in base MATLAB.');
end
for name = {'models','work','results'}
    folder = fullfile(root,name{1});
    if ~isfolder(folder), mkdir(folder); end
end
addpath(fullfile(root,'models'),'-begin');
end
