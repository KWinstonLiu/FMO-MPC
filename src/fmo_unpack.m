function [r,s] = fmo_unpack(c,t,raw)
% Decode and validate a time-major Monitor log.
% Inputs: context, 61 times, 61x408 samples. Outputs: result and original metrics.
d = fmo_layout();
K = c.K;
assert(isequal(size(raw),[K+1,d.logWidth]),'Expected a 61-by-408 Array log.');
assert(numel(t)==K+1 && max(abs(t(:)-(0:K)'*c.mpc.Ts))<1e-10,'Unexpected time grid.');
data = raw.';
v = data(158:end,:);
assert(isequal(v(d.valid,:),[ones(1,K),0]),'Expected 60 solves followed by one observation.');
assert(isequal(v(d.calls,:),[1:K,K]),'Controller did not solve exactly once per interval.');
r.method = c.method;
r.time = t(:).';
r.X = data(1:7,:);
r.preview = reshape(data(8:154,:),7,21,K+1);
r.Xref = data(8:14,:);
r.referenceTime = data(155,1:K);
r.U = data(156:157,1:K);
r.terminalCalls = v(d.calls,end);
r.terminalValid = v(d.valid,end);
for j = 1:numel(d.names)
    r.(d.names{j}) = v(j,1:K);
end
r.warm = reshape(v(d.guess,1:K),2,20,K);
r.predU = reshape(v(d.plan,1:K),2,20,K);
r.predX = reshape(v(d.pred,1:K),7,21,K);
r.offlineTime = c.offlineTime;
r.setupTime = c.fmo.setupTime;
r.setupModelQueries = c.fmo.setupModelQueries;
assert(all(isfinite([r.X(:);r.U(:);r.predU(:);r.predX(:);r.preview(:)])));
assert(all(r.onlineTime >= 0 & r.wrapperTime >= 0 & r.algorithmTime >= 0));
assert(isequal(r.deadlineMiss,double(r.onlineTime>c.mpc.Ts)));
assert(isequal(r.wrapperMiss,double(r.wrapperTime>c.mpc.Ts)));
assert(isequal(r.U,reshape(r.predU(:,1,:),2,K)),'Applied command differs from planned first move.');
assert(isequal(r.X(:,1:K),reshape(r.predX(:,1,:),7,K)),'Prediction starts from a stale state.');
assert(isequal(r.X(:,1),c.x0),'Plant initial state was not reset.');
g = zeros(2,20);
for i = 1:K+1
    R = c.reference((i-1)*c.mpc.Ts+(0:20)*c.mpc.Ts);
    assert(norm(r.preview(:,:,i)-R,inf)<1e-11,'Preview mismatch at sample %d.',i-1);
    if i>K, break; end
    assert(isequal(g,r.warm(:,:,i)),'Warm-start mismatch at sample %d.',i-1);
    g = r.predU(:,[2:end,end],i);
    g(:,end)=0;
end
s = c.evaluate(r,c.mpc);
r.actualViolation = s.actualViolation;
r.actualViolationFlag = s.actualViolation>c.mpc.feasTol;
r.predictedViolationFlag = r.maxViolation>c.mpc.feasTol;
r.lateralError = s.lateralError;
r.cumulativeCost = s.cumulativeCost;
end
