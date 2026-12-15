function path = fmo_library(category,name)
% Locate a Simulink library block, allowing line breaks.
% Inputs: library category, block name. Output: exact source path.
path = ['simulink/' category '/' name];
if getSimulinkBlockHandle(path) == -1
    pattern = ['^' strrep(name,' ','\s+') '$'];
    matches = find_system('simulink','SearchDepth',2,'RegExp','on','Name',pattern);
    assert(isscalar(matches),'Cannot uniquely resolve library block %s.',path);
    path = matches{1};
end
end
