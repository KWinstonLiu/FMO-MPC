function mdl = build_stage1(rebuild)
% Input: optional logical rebuild. Output: loaded model name. Run: mdl = build_stage1();
% Existing files are reused by default. Explicit rebuild preserves a timestamped backup.
if nargin==0, rebuild = false; end
root = fmo_paths();
mdl = 'FMO_FourWheel';
file = fullfile(root,'models',[mdl '.slx']);
load_system('simulink');
if bdIsLoaded(mdl)
    assert(strcmpi(get_param(mdl,'FileName'),file),'A different model with this name is loaded.');
    if ~rebuild, return; end
    assert(strcmp(get_param(mdl,'Dirty'),'off'),'Save any pending changes before rebuilding.');
    close_system(mdl,0);
end
if isfile(file)
    if ~rebuild
        load_system(file);
        return
    end
    stamp = char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
    copyfile(file,fullfile(root,'models',[mdl '_' stamp '.slx']));
end
new_system(mdl,'Model');
try
    fmo_configure(mdl,3);
    sfun = fmo_library('User-Defined Functions','Level-2 MATLAB S-Function');
    add_block(sfun,[mdl '/Reference Generator'],'FunctionName','fmo_ref_sfun', ...
        'Position',[45 203 235 257]);
    add_block(sfun,[mdl '/Controller'],'FunctionName','fmo_controller_sfun', ...
        'Position',[390 35 610 345]);
    add_block(sfun,[mdl '/Vehicle Plant'],'FunctionName','fmo_plant_sfun', ...
        'Position',[745 55 925 115]);
    add_block(fmo_library('Discrete','Unit Delay'),[mdl '/Warm Start'], ...
        'InitialCondition','0','SampleTime','0.05','Orientation','left', ...
        'Position',[450 425 545 470]);
    gotoPath = fmo_library('Signal Routing','Goto');
    fromPath = fmo_library('Signal Routing','From');
    add_block(gotoPath,[mdl '/Publish State'],'GotoTag','FMO_X','TagVisibility','local', ...
        'Position',[975 65 1050 105]);
    add_block(fromPath,[mdl '/State Feedback'],'GotoTag','FMO_X','Position',[110 135 195 169]);
    add_block(fromPath,[mdl '/Measured State'],'GotoTag','FMO_X','Position',[800 190 885 222]);
    add_block(gotoPath,[mdl '/Publish Reference'],'GotoTag','FMO_REF','TagVisibility','local', ...
        'Position',[292 285 365 317]);
    add_block(fromPath,[mdl '/Preview Log'],'GotoTag','FMO_REF','Position',[795 247 885 279]);
    add_block(fmo_library('Signal Routing','Mux'),[mdl '/Performance Monitor'], ...
        'Inputs','4','DisplayOption','bar','Position',[1010 178 1018 406]);
    add_block(fmo_library('Sinks','To Workspace'),[mdl '/Log'], ...
        'VariableName','fmoLog','SaveFormat','Array','MaxDataPoints','inf', ...
        'Decimation','1','SampleTime','-1','Position',[1100 270 1225 314]);

    % 06.1 Wire current state, prediction preview and shifted input plan.
    wire(mdl,'State Feedback/1','Controller/1','x_k');
    wire(mdl,'Reference Generator/1','Controller/2','preview');
    wire(mdl,'Controller/1','Vehicle Plant/1','u_k');
    wire(mdl,'Vehicle Plant/1','Publish State/1','x');
    wire(mdl,'Controller/2','Warm Start/1','nextGuess');
    wire(mdl,'Warm Start/1','Controller/3','guess');
    wire(mdl,'Reference Generator/1','Publish Reference/1','');
    % 06.2 Collect one vector per major sample, with independent tout.
    wire(mdl,'Measured State/1','Performance Monitor/1','state');
    wire(mdl,'Preview Log/1','Performance Monitor/2','horizon');
    wire(mdl,'Controller/1','Performance Monitor/3','');
    wire(mdl,'Controller/3','Performance Monitor/4','diagnostics');
    wire(mdl,'Performance Monitor/1','Log/1','frame');
    for name = {'Controller','Vehicle Plant','Reference Generator'}
        set_param([mdl '/' name{1}],'BackgroundColor','lightBlue');
    end
    set_param([mdl '/Warm Start'],'BackgroundColor','yellow');
    set_param(mdl,'SimulationCommand','update');
    save_system(mdl,file);
    fprintf('[PASS] Updated and saved %s\n',file);
catch err
    close_system(mdl,0);
    rethrow(err)
end
end

function wire(mdl,from,to,label)
h = add_line(mdl,from,to,'autorouting','on');
if ~isempty(label), set_param(h,'Name',label); end
end
