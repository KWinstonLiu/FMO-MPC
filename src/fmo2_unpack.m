function r = fmo2_unpack(c,t,raw)
% Decode a 20 Hz Stage II monitor without replacing any plant sample.
% c = fmo_prepare(), t = controller time, raw = 61 x 408 fmoLog.
% Stage I's fmo_unpack checks call count, first move, preview, warm start,
% prediction initial state, deadline flags and controller time grid.
m = c.mpc;
d = fmo_layout();
K = c.K;
assert(K==60 && m.Ts==0.05 && m.N==20 && m.nx==7 && m.nu==2 && ...
    isequal(m.xIdx(:),[4;7]) && m.feasTol==1e-5, ...
    'FMO2:Config','Expected Stage I 7x2 controller settings, Ts=0.05, N=20, K=60.');
assert(isnumeric(raw) && isreal(raw) && isequal(size(raw),[K+1,d.logWidth]) && ...
    d.logWidth==408 && isnumeric(t) && isvector(t) && isreal(t) && ...
    numel(t)==K+1 && all(isfinite(t(:))) && max(abs(t(:)-(0:K)'*m.Ts))<1e-10, ...
    'FMO2:Grid','Expected 61 x 408 samples on 0:0.05:3 at the controller rate.');
assert(all(isfinite(raw(:,1:157)),'all') && all(raw(:,155)>=0) && ...
    all(raw(end,156:157)==0),'FMO2:Monitor','Invalid signals or nonzero terminal command.');

% Position [m], yaw [rad], speed [m/s], yaw rate [rad/s], road angle [rad].
tol = [1e-3;1e-3;1e-3;1e-2;1e-2;1e-3;1e-3];
initial = raw(1,1:7).';
err = initial-c.x0(:);
assert(all(abs(err)<=tol),'FMO2:InitialState', ...
    'Initial state exceeds tolerance. Observed minus target: %s',mat2str(err.',8));
% Only the local decoder's exact reset assertion uses the measured value.
% The caller retains the nominal c.x0 and the original controller model.
decoder = c;
decoder.x0 = initial;
[r,s] = fmo_unpack(decoder,t,raw);
r.performance = s;
r.initialTarget = c.x0(:);
r.initialError = err;
r.initialTolerance = tol;
r.sampleTime = m.Ts;
r.feasTol = m.feasTol;

times = [r.referenceTime;r.solveTime;r.algorithmTime;r.onlineTime;r.wrapperTime];
assert(all(isfinite(times) & times>=0,'all') && ...
    all(isfinite([r.exitflag,r.iterations,r.cost,r.maxViolation])) && ...
    all(r.iterations>=0) && all(r.maxViolation>=0), ...
    'FMO2:Diagnostics','Missing or invalid solver diagnostics.');
assert(all(isfinite([s.lateralRMSE s.maxLateralError s.closedLoopCost])) && ...
    all(isfinite(s.cumulativeCost)),'FMO2:Performance','Invalid tracking cost or error.');
assert(all(r.exitflag>0 & r.onlineQPDim==m.nu & r.modelRollouts>0 & ...
        r.modelSteps==m.N*r.modelRollouts),'FMO2:FMO','Invalid FMO status or model counters.');

% Independently recover residuals from all 20 predicted states and moves.
% For measured constraints, compare x(k+1) and u(k) as in Stage I.
predicted = boundsExcess(r.predX(m.xIdx,2:end,:),r.predU,m);
predicted = reshape(max(predicted,[],[1 2]),1,K);
assert(max(abs(predicted-r.maxViolation))<1e-10 && all(predicted<=m.feasTol), ...
    'FMO2:Prediction','Inconsistent or infeasible predicted trajectory.');
r.actualExcess = boundsExcess(r.X(m.xIdx,2:end),r.U,m);
assert(max(abs(max(r.actualExcess,[],1)-r.actualViolation))<1e-10, ...
    'FMO2:Measured','Measured constraint check disagrees with Stage I evaluator.');

% Stage II compares each prediction against the next measured plant state.
% Later planned moves are not all applied, so this is a one-step metric.
r.predictionScale = [1;1;deg2rad(10);1;1;0.5;deg2rad(10)];
r.oneStepError = reshape(r.predX(:,2,:),m.nx,K)-r.X(:,2:end);
r.oneStepRMSEByState = sqrt(mean(r.oneStepError.^2,2));
r.oneStepRMSE = sqrt(mean((r.oneStepError./r.predictionScale).^2,'all'));
end

function a = boundsExcess(x,u,m)
% Row order: vx, equivalent front angle, acceleration command, steer-rate command.
a = max(0,[max(x-m.xMax,m.xMin-x);max(u-m.uMax,m.uMin-u)]);
end
