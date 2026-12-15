function mdl=build_stage2(variant,rebuild)
% Independent Stage II SLX files. Use Stage_II from the repository root.
if nargin<1,variant="14DOF";end
if nargin<2,rebuild=false;end
root=fmo_paths(true);
variant=upper(string(variant));
assert(isscalar(variant) && any(variant==["14DOF","3DOF"]),'Use 14DOF or 3DOF.');
mdl=char("FMO_StageII_"+variant);
loc=fullfile(root,'models');
file=fullfile(loc,[mdl '.slx']);
addpath(loc,'-begin');
load_system('simulink');
if variant=="14DOF"
    % When the initialized working copy was cleared, never pair a saved
    % top model with the factory standstill wheel/drivetrain conditions.
    base=fullfile(root,'work','vehicle_R2024b');
    if isfile(file) && ~rebuild && (~isfile(fullfile(base,'PassVeh14DOF.slx')) || ...
            ~isfile(fullfile(base,'Driveline.slx')))
        error('FMO2:MissingVehicle','Vehicle workspace missing. Run build_stage2(''14DOF'',true) in a fresh session.');
    end
    folder=fmo2_vdb(root);
end
if bdIsLoaded(mdl)
    assert(strcmpi(get_param(mdl,'FileName'),file) && strcmpi(get_param(mdl,'Dirty'),'off'), ...
        'Save edits or close other models with this name before building.');
    if ~rebuild,configure(mdl);return;end
    close_system(mdl,0);
end
if isfile(file) && ~rebuild
    load_system(file);
    configure(mdl);
    if variant=="14DOF"
        set_param(mdl,'SimulationMode','normal','ModelReferenceSimulationModeOverride','all-normal');
    end
    return
end
if isfile(file)
    stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
    copyfile(file,fullfile(loc,[mdl '_' stamp '.slx']));
end
try
    if variant=="14DOF"
        % Source model has the factory workspace, variant choices and dictionary.
        load_system(fullfile(folder,'DLCReferenceApplication.slx'));
        save_system('DLCReferenceApplication',file,'OverwriteIfChangedOnDisk',true);
        if ~bdIsLoaded(mdl),load_system(file);end
        fmo2_init_car(mdl,folder);
        fmo2_car(mdl);
    else
        new_system(mdl);
        set_param(mdl,'SimulationMode','normal','SolverType','Fixed-step','Solver','ode4', ...
            'FixedStep','0.001','EnableMultiTasking','off','AlgebraicLoopMsg','error');
        fmo2_loop(mdl,[145 95 340 210]);
        p=[mdl '/Dual Track'];
        add_block('built-in/SubSystem',p,'Position',[542 95 756 210],'BackgroundColor','lightBlue');
        fmo2_dual(p,0.001);
        add_line(mdl,'MPC/1','Dual Track/1','autorouting','on');
        add_line(mdl,'Dual Track/1','MPC/1','autorouting','on');
    end
    configure(mdl);
    set_param(mdl,'StartTime','0','StopTime','3','ReturnWorkspaceOutputs','on', ...
        'SignalLogging','off','SaveTime','on','TimeSaveName','tout','FastRestart','off');
    fprintf('Updating %s ...\n',mdl);
    set_param(mdl,'SimulationCommand','update');
    save_system(mdl,file);
    fprintf('Model ready: %s\n',file);
catch e
    if bdIsLoaded(mdl),close_system(mdl,0);end
    rethrow(e)
end
end

function configure(mdl)
% Match Stage I: unused solver diagnostic entries are intentionally NaN.
% fmo2_unpack and fmo2_telemetry reject nonfinite physical and optimization data.
if ~strcmpi(get_param(mdl,'SignalInfNanChecking'),'none')
    set_param(mdl,'SignalInfNanChecking','none');
end
end
