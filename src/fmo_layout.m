function d = fmo_layout()
% Shared flat double signal layout.
% Input: none. Output: names, offsets and widths.
persistent spec
if isempty(spec)
    s.names = {'valid','calls','solveTime','onlineTime','algorithmTime','wrapperTime', ...
        'iterations','funcCount','exitflag','cost','firstorderopt','maxViolation', ...
        'qpIterations','qpExitflag','correctionScale','onlineQPDim','modelRollouts', ...
        'faceIterations','faceActive','faceSuccess','anchorAccepted','modelSteps', ...
        'deadlineMiss','wrapperMiss'};
    for j = 1:numel(s.names), s.(s.names{j}) = j; end
    s.guess = numel(s.names)+(1:40);
    s.plan = s.guess(end)+(1:40);
    s.pred = s.plan(end)+(1:147);
    s.width = s.pred(end);
    s.logWidth = 7+148+2+s.width;
    spec = s;
end
d = spec;
end
