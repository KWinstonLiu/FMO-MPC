function [u,next,record] = fmo_frame(c,k,x,ref,warm,calls)
% One effective sample or the terminal observation.
% Inputs: context, zero-based k, state[7], timed reference[148], guess[40], prior calls.
% Outputs: command[2], next guess[40], diagnostics and predictions[251].
d = fmo_layout();
assert(k == calls && k >= 0 && k <= c.K,'FMO:Sequence','Unexpected control sample %g.',k);
if k == c.K
    u = zeros(2,1);
    next = warm(:);
    record = zeros(d.width,1);
    record(d.calls) = calls;
    return
end
assert(all(isfinite([x(:);warm(:);ref(:)])),'Nonfinite controller input.');
clockOnline = tic;
[u,nextGuess,info,U,X] = fmo_control(c,x,reshape(ref(1:147),7,21),reshape(warm,2,20));
online = ref(148) + toc(clockOnline);
assert(all(isfinite([U(:);X(:);info.cost;info.maxViolation])),'Nonfinite solution.');
next = nextGuess(:);
record = nan(d.width,1);
record(d.valid) = 1;
record(d.calls) = calls+1;
record(d.onlineTime) = online;
record(d.deadlineMiss) = double(online > c.mpc.Ts);
fields = fieldnames(info);
for i = 1:numel(fields)
    name = fields{i};
    record(d.(name)) = info.(name);
end
record(d.modelSteps) = c.mpc.N*info.modelRollouts;
record(d.guess) = warm(:);
record(d.plan) = U(:);
record(d.pred) = X(:);
end
