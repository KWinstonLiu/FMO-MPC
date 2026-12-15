function summary = verify_fmo(varargin)
%VERIFY_FMO Check the controller algebra and the four-wheel closed loop.
%   verify_fmo()               Run in base MATLAB.
%   verify_fmo(r14,r3)         Also replay feedback from Stage_II results.
%   verify_fmo(r14)            Check just one additional plant.
% Replay uses recorded measurements, with a newly computed input plan at
% each step. No Vehicle Dynamics Blockset license is needed for replay.
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'src'),'-begin');
c = fmo_prepare();
checkAlgebra(c);
r = Stage_I('matlab',false);
checkRun(r);
assert(abs(r.performance.lateralRMSE-0.104944346355192)<1e-6);
assert(abs(r.performance.closedLoopCost-0.189291375688168)<1e-6);
assert(abs(r.performance.maxLateralError-0.257330223094439)<1e-6);
assert(all(r.onlineQPDim==2 & r.modelRollouts==7 & r.modelSteps==140));
assert(all(r.faceSuccess==1 & r.anchorAccepted==1 & r.correctionScale==1));
assert(sum(r.faceActive>0)==2);
assert(max(abs(r.predX(:,2,:)-reshape(r.X(:,2:end),7,1,60)),[],'all')<1e-10);
summary = zeros(1+numel(varargin),2);
summary(1,:) = [r.performance.lateralRMSE r.performance.closedLoopCost];
fprintf('PASS  Controller algebra and 60 four-wheel closed-loop updates.\n');
for p = 1:numel(varargin)
    source = varargin{p};
    assert(isequal(size(source.X),[7 61]) && isequal(size(source.U),[2 60]), ...
        'Pass a result from Stage_II with 61 measurements and 60 commands.');
    r = replay(c,source.X);
    checkRun(r);
    delta = max(abs(r.U-source.U),[],'all');
    assert(delta<1e-6,'Command replay error %.3g exceeds the tolerance.',delta);
    assert(isequal(r.faceActive,source.faceActive),'Active tail count changed.');
    summary(p+1,:) = [r.performance.lateralRMSE r.performance.closedLoopCost];
    fprintf('PASS  %s | 60 feedback samples | max command difference %.3g\n', ...
        source.plant,delta);
end
end

function checkRun(r)
assert(r.terminalCalls==60 && all(r.exitflag>0) && all(r.onlineQPDim==2));
assert(~any(r.predictedViolationFlag | r.actualViolationFlag));
end

function r = replay(c,X)
d = fmo_layout();
raw = zeros(c.K+1,d.logWidth);
warm = zeros(40,1);
calls = 0;
for k = 0:c.K
    x = X(:,k+1);
    ref = fmo_reference(k);
    clock = tic;
    [u,warm,record] = fmo_frame(c,k,x,ref,warm,calls);
    calls = record(d.calls);
    if k<c.K
        record(d.wrapperTime) = toc(clock);
        record(d.wrapperMiss) = double(record(d.wrapperTime)>c.mpc.Ts);
    end
    raw(k+1,:) = [x;ref;u;record].';
end
r = fmo2_unpack(c,(0:c.K)'*c.mpc.Ts,raw);
end

function checkAlgebra(c)
f = c.fmo;
m = c.mpc;
assert(isequal(size(f.J),[120 40]) && isequal(size(f.V),[40 2]));
[~,status] = chol(f.H);
assert(status==0 && norm(f.V(1:2,:)-eye(2),'fro')<1e-12);
assert(norm(f.H(f.tailIdx,:)*f.V,'fro')<1e-8);
assert(norm(f.Htt*f.W-eye(38),'fro')<1e-8);
% Fixed-face solution with one lower and one upper bound active.
lo = f.uLow(f.tailIdx);
hi = f.uHigh(f.tailIdx);
goal = (lo+hi)/2;
goal(1:2) = [lo(1);hi(2)];
raw = goal+f.W(:,1:2)*[-.01;.01];
[z,T,~,n,ok] = c.tail(raw,f.W,f.V(3:end,:),lo,hi,f);
assert(ok && n==2 && norm(z-goal,inf)<1e-8 && norm(T(1:2,:),inf)<1e-8);
% Interior, edge and vertex optima of a two-dimensional box problem.
A = [eye(2);-eye(2)];
for target = [.2 2 2;-.3 .5 -3]
    d = c.planeQP(eye(2),-target,A,ones(4,1),f);
    assert(norm(d-min(1,max(-1,target)),inf)<1e-10);
end
% Weighted residual equals the objective after the initial state cost is added.
U = repmat([.2;.03],1,m.N);
X = zeros(m.nx,m.N+1);
X(:,1) = c.x0;
for k = 1:m.N
    X(:,k+1) = c.plantDT(X(:,k),U(:,k));
end
ref = c.reference((0:m.N)*m.Ts);
E = X-ref;
res = c.residual(X,U,ref,f);
J = sum(E(:,1:end-1).*(m.Q*E(:,1:end-1)),'all') + ...
    sum(U.*(m.R*U),'all') + E(:,end)'*m.Qf*E(:,end);
assert(abs(res'*res+E(:,1)'*m.Q*E(:,1)-J)<1e-10*(1+J));
end
