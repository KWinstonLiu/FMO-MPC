function c = fmo_prepare()
%FMO_PREPARE Construct the controller and prediction model once per session.
% The experiment has a fixed configuration. No online state is cached here.
% The caller owns the 2-by-20 shifted input plan and the measured state.
persistent config
if isempty(config)
    clock = tic;
    c = baseParameters();
    c.method = 'FMO-MPC';
    c.fmo = prepareFMO(c.plantDT,c.mpc);
    c.solve = @solveFMO;
    c.evaluate = @evaluatePerformance;
    c.residual = @fmoResidual;
    c.tail = @fmoConditionalTail;
    c.planeQP = @fmoPlaneQP;
    c.offlineTime = toc(clock);
    config = c;
else
    c = config;
end
end

function c = baseParameters()
%% Vehicle parameters
% Vehicle body parameters
p.m = 1500; % Vehicle mass [kg]
p.Iz = 2500; % Yaw moment of inertia [kg*m^2]

% Vehicle geometry
p.lf = 1.2; % CoG to front axle [m]
p.lr = 1.4; % CoG to rear axle [m]
p.tf = 1.6; % Front track width[m]
p.tr = 1.6; % Rear track width [m]
p.L = p.lf + p.lr; % Wheelbase [m]

% Tire parameters; wheel order: FL, FR, RL, RR
p.Calpha = [40000;
            40000;
            45000;
            45000]; % Cornering stiffness [N/rad]
p.mu = 0.9 * ones(4,1);
p.g = 9.81;

% Wheel positions relative to the center of gravity
% Columns: longitudinal and lateral position
p.wheelPos = [p.lf, p.tf/2;
              p.lf, -p.tf/2;
             -p.lr, p.tr/2;
             -p.lr, -p.tr/2];

% Static normal loads
p.Fz = p.m * p.g / (2 * p.L) * [p.lr; p.lr; p.lf; p.lf];

% Longitudinal force distribution
p.b = p.Fz / (p.m * p.g);

% Maximum available tire forces
p.Fmax = p.mu.* p.Fz;

% Sampling time
Ts = 0.05; % [s]

% Unified continuous and discrete plant interfaces
plantCT = @(x,u) vehicleDynamics(x,u,p);
plantDT = @(x,u) rk4Step(x,u,Ts,p);
%% Unified MPC Parameters
mpc.Ts = Ts;
mpc.N = 20;

% State and input dimension
mpc.nx = 7;
mpc.nu = 2;

% State tracking weights
% State order: X, Y, psi, vx, vy, r, delta
mpc.Q = diag([4,4,10,1,0,0,0]);

% Control input weights
mpc.R = diag([0.1,0.5]);

% Terminal state weight
mpc.Qf = 3 * mpc.Q;

% Input constraints
mpc.uMin = [-3; -deg2rad(30)];
mpc.uMax = [2.5; deg2rad(30)];

% Constrained states: vx and delta
mpc.xIdx = [4;7];
mpc.xMin = [3; -deg2rad(30)];
mpc.xMax = [20;deg2rad(30)];

% Numerical feasibility tolerance
mpc.feasTol = 1e-5;

%% Reference Trajectory and Initial Conditions
vRef = 10;
Rc = 60;

reference = @(t) circularReference(t,vRef,Rc,p.L);

x0MPC = [0;
         -0.25;
         0;
         10;
         0;
         0;
         0];

TsimMPC = 3;
c.p = p;
c.mpc = mpc;
c.plantDT = plantDT;
c.plantCT = plantCT;
c.reference = reference;
c.x0 = x0MPC;
c.duration = TsimMPC;
c.K = round(TsimMPC/Ts);
end

function fmo = prepareFMO(plantDT,mpc)
%% FMO-MPC Initialization
setupTimer = tic;

% FMO-MPC configuration
fmo = struct();

N  = mpc.N;
nx = mpc.nx;
nu = mpc.nu;

% Total number of control variables
nz = nu*N;

% First-move and tail indices
fmo.firstIdx = 1:nu;
fmo.tailIdx = nu+1:nz;

% Numerical parameters
fmo.epsFD = 1e-5;
fmo.feasTol = 1e-9;
fmo.activeTol = 1e-9;
fmo.qpTol = 1e-10;
fmo.clipTol = 1e-8;
fmo.costTol = 1e-13;

% Backtracking parameters
fmo.stepScales = [1,0.5,0.25,0.125];

% Maximum conditional tail iterations
fmo.maxFaceIterations = 2*numel(fmo.tailIdx);

% Weighted task-output residuals
% Output order: X, Y, psi, vx
fmo.outputIdx = 1:4;

fmo.cw = repmat( ...
    sqrt(diag(mpc.Q(1:4,1:4))),1,N);

fmo.cw(:,end) = ...
    sqrt(diag(mpc.Qf(1:4,1:4)));

% Weighted input residuals
fmo.uw = sqrt(diag(mpc.R));

% Input constraints
fmo.uLow = repmat(mpc.uMin,N,1);
fmo.uHigh = repmat(mpc.uMax,N,1);

% State constraints
fmo.stateLow = repmat(mpc.xMin,N,1);
fmo.stateHigh = repmat(mpc.xMax,N,1);

% Nominal straight-driving operating point
fmo.xTrim = [0;0;0;10;0;0;0];
fmo.uTrim = zeros(nu,1);

% Discrete-time linearization
A = zeros(nx,nx);
B = zeros(nx,nu);

for j = 1:nx

    h = zeros(nx,1);
    h(j) = fmo.epsFD;

    A(:,j) = ...
        (plantDT(fmo.xTrim+h,fmo.uTrim) ...
        -plantDT(fmo.xTrim-h,fmo.uTrim)) ...
        /(2*fmo.epsFD);

end

for j = 1:nu

    h = zeros(nu,1);
    h(j) = fmo.epsFD;

    B(:,j) = ...
        (plantDT(fmo.xTrim,fmo.uTrim+h) ...
        -plantDT(fmo.xTrim,fmo.uTrim-h)) ...
        /(2*fmo.epsFD);

end

fmo.A = A;
fmo.B = B;

% Number of offline model queries
fmo.setupModelQueries = 2*(nx+nu);

% Frozen horizon response matrices
ny = numel(fmo.outputIdx);
nc = numel(mpc.xIdx);

S = zeros(nx,nz);

outputResponse = zeros(ny*N,nz);
boundsResponse = zeros(nc*N,nz);

for k = 1:N

    % Propagate input sensitivities
    S = A*S;

    cols = (k-1)*nu+(1:nu);

    S(:,cols) = B;

    % Weighted task-output response
    rowsY = (k-1)*ny+(1:ny);

    outputResponse(rowsY,:) = ...
        fmo.cw(:,k).*S(fmo.outputIdx,:);

    % Constrained-state response
    rowsC = (k-1)*nc+(1:nc);

    boundsResponse(rowsC,:) = ...
        S(mpc.xIdx,:);

end

% Weighted input response
inputResponse = diag(repmat(fmo.uw,N,1));

% Complete frozen residual Jacobian
fmo.J = [outputResponse;
         inputResponse];

% Frozen constraint response
fmo.G = boundsResponse;

% Gauss-Newton Hessian
fmo.H = fmo.J.'*fmo.J;

% Hessian partition
fmo.Hff = fmo.H( ...
    fmo.firstIdx,fmo.firstIdx);

fmo.Hft = fmo.H( ...
    fmo.firstIdx,fmo.tailIdx);

fmo.Htf = fmo.H( ...
    fmo.tailIdx,fmo.firstIdx);

fmo.Htt = fmo.H( ...
    fmo.tailIdx,fmo.tailIdx);

% First-move-oriented search directions
fmo.V = [eye(nu);
         -(fmo.Htt\fmo.Htf)];

% Tail residual Jacobian
Jt = fmo.J(:,fmo.tailIdx);

% Conditional tail completion matrix
fmo.K = fmo.Htt\Jt.';

% Inverse tail Hessian for active-face correction
fmo.W = fmo.Htt\eye(numel(fmo.tailIdx));

% Store offline initialization time
fmo.setupTime = toc(setupTimer);

end

function r = fmoResidual(Xpred,U,Xref,fmo)

    % Future task-output tracking errors
    E = Xpred(fmo.outputIdx,2:end) ...
        -Xref(fmo.outputIdx,2:end);

    % Current vehicle heading
    psi = Xpred(3,1);

    % Global position errors
    ex = E(1,:);
    ey = E(2,:);

    % Transform position errors into the body frame
    E(1,:) = cos(psi)*ex+sin(psi)*ey;
    E(2,:) = -sin(psi)*ex+cos(psi)*ey;

    % Wrap heading error into [-pi,pi)
    E(3,:) = mod(E(3,:)+pi,2*pi)-pi;

    % Weighted control performance residual
    rPerformance = fmo.cw.*E;

    % Weighted control input residual
    rInput = fmo.uw.*U;

    % Complete joint residual
    r = [rPerformance(:);
         rInput(:)];

end

%% FMO-MPC Feasibility
function [ok,maxViolation] = ...
    fmoFeasible(U,Xpred,fmo,mpc)

    % Numerical validity
    if any(~isfinite(U(:))) || ...
            any(~isfinite(Xpred(:)))

        ok = false;
        maxViolation = Inf;

        return;

    end

    % Vectorized control sequence
    z = U(:);

    % Input constraint residuals
    inputUpper = z-fmo.uHigh;
    inputLower = fmo.uLow-z;

    % Nonlinear state constraint residuals
    stateResidual = mpcStateResidual( ...
        Xpred,mpc);

    % Maximum predicted constraint violation
    maxViolation = max([ ...
        0;
        inputUpper;
        inputLower;
        stateResidual]);

    % Feasibility status
    ok = maxViolation <= fmo.feasTol;

end

%% FMO-MPC Control Sequence Clipping
function Uclip = fmoClip(x,U,mpc)

    % Enforce individual control input bounds
    Uclip = min(max(U,mpc.uMin),mpc.uMax);

    % Steering angle constraints
    angleIdx = find(mpc.xIdx==7,1);

    deltaMin = mpc.xMin(angleIdx);
    deltaMax = mpc.xMax(angleIdx);

    % Predicted steering angles
    deltaPred = x(7) ...
        +mpc.Ts*cumsum(Uclip(2,:));

    % Check cumulative steering angle constraints
    if any(deltaPred < deltaMin) || ...
            any(deltaPred > deltaMax)

        delta = x(7);

        for k = 1:size(Uclip,2)

            % Desired next steering angle
            deltaNext = delta ...
                +mpc.Ts*Uclip(2,k);

            % Enforce steering angle limits
            deltaNext = min(max( ...
                deltaNext,deltaMin),deltaMax);

            % Recover the feasible steering rate
            Uclip(2,k) = ...
                (deltaNext-delta)/mpc.Ts;

            delta = deltaNext;

        end

    end

end

%% Conditional Tail Active-Set Optimization
function [z,tangent,it,nActive,success] = ...
    fmoConditionalTail(raw,W,V,lo,hi,fmo)

    % Active-set indicator
    %  0: Free coordinate
    % +1: Active upper bound
    % -1: Active lower bound
    side = zeros(size(raw));

    % Conditional tail active-set iterations
    for it = 1:fmo.maxFaceIterations

        % Identify active coordinates
        ids = find(side);

        if isempty(ids)

            % Unconstrained conditional optimum
            z = raw;

        else

            % Active principal block of inverse Hessian
            block = W(ids,ids);

            % Active bound values
            goal = lo(ids);

            upper = side(ids)>0;

            goal(upper) = hi(ids(upper));

            % Signed active constraint multipliers
            lambda = block\(raw(ids)-goal);

            % Recover the conditional tail solution
            z = raw-W(:,ids)*lambda;

            % Enforce active coordinates exactly
            z(ids) = goal;

        end

        % Check primal feasibility
        [violation,index] = max( ...
            max(z-hi,lo-z));

        if violation > fmo.activeTol

            % Add the most violated constraint
            if z(index)>hi(index)

                side(index) = 1;

            else

                side(index) = -1;

            end

            continue;

        end

        % Check dual feasibility
        if isempty(ids)

            tangent = V;

        else

            % Signed multiplier consistency
            [dual,index] = min( ...
                side(ids).*lambda);

            if dual < -fmo.activeTol

                % Release an inconsistent active constraint
                side(ids(index)) = 0;

                continue;

            end

            % Active-face tangent correction
            tangent = V ...
                -W(:,ids)*(block\V(ids,:));

            % Enforce zero motion on active coordinates
            tangent(ids,:) = 0;

        end

        % Successful active-set solution
        nActive = numel(ids);
        success = true;

        return;

    end

    % Fallback if the active-set iteration limit is reached
    z = min(max(raw,lo),hi);

    tangent = V;

    nActive = 0;
    success = false;

end

%% Two-Dimensional QP Solver
function best = fmoPlaneQP(H,g,A,b,fmo)

    tol = fmo.qpTol;

    % Unconstrained quadratic optimum
    z = -(H\g);

    slack = A*z-b;

    % Case 1: Unconstrained optimum is feasible
    if max(slack)<=tol

        best = z;

        return;

    end

    % Case 2: Single active constraint

    % Violated constraints
    bad = find(slack>tol);

    normals = A(bad,:);

    % Hessian-weighted constraint normals
    hinvNormals = (H\normals.').';

    denominator = sum( ...
        normals.*hinvNormals,2);

    % Project onto violated constraint boundaries
    trial = z.' ...
        -(slack(bad) ...
        ./max(denominator,1e-25)) ...
        .*hinvNormals;

    % Check feasibility of projected candidates
    ok = all(trial*A.'<=b.'+tol,2);

    first = find(ok,1);

    if ~isempty(first)

        best = trial(first,:).';

        return;

    end

    % Case 3: Search feasible boundary segments

    % Zero-step fallback
    best = zeros(2,1);
    bestCost = 0;

    for i = 1:size(A,1)

        % Boundary normal
        normal = A(i,:).';

        n2 = normal.'*normal;

        % Ignore degenerate constraints
        if n2<1e-20

            continue;

        end

        % Particular point on the boundary
        p = normal*(b(i)/n2);

        % Direction tangent to the boundary
        axis = [-normal(2);
                 normal(1)];

        % Remaining constraints along the boundary
        denominator = A*axis;

        remaining = b-A*p;

        pos = denominator>1e-12;
        neg = denominator< -1e-12;

        % Check parallel constraints
        if any(remaining(~(pos|neg)) < -tol)

            continue;

        end

        % Feasible interval along the boundary
        low = max([-Inf; ...
            remaining(neg)./denominator(neg)]);

        high = min([Inf; ...
            remaining(pos)./denominator(pos)]);

        if low>high+tol

            continue;

        end

        % Unconstrained optimum on the boundary
        t = -(axis.'*(H*p+g)) ...
            /(axis.'*H*axis);

        % Restrict the optimum to the feasible interval
        t = min(max(t,low),high);

        % Recover the candidate
        d = p+t*axis;

        % Evaluate the quadratic objective
        cost = 0.5*d.'*H*d+g.'*d;

        % Update the best candidate
        if cost<bestCost

            bestCost = cost;
            best = d;

        end

    end

end

%% FMO-MPC Optimization Solver
function [Uopt,Xpred,info] = solveFMO( ...
    x0,Xref,Uguess,plantDT,fmo,mpc)

    N  = mpc.N;
    nu = mpc.nu;

    % ============================================================
    % Step 1. Warm-start initialization
    % ============================================================

    Uopt = Uguess;

    Xpred = mpcRollout( ...
        x0,Uopt,plantDT);

    modelRollouts = 1;

    % Check the initial control sequence
    [flag,~] = fmoFeasible( ...
        Uopt,Xpred,fmo,mpc);

    % Reset an infeasible warm start
    if ~flag

        Uopt = zeros(nu,N);

        Xpred = mpcRollout( ...
            x0,Uopt,plantDT);

        modelRollouts = modelRollouts+1;

        [flag,~] = fmoFeasible( ...
            Uopt,Xpred,fmo,mpc);

    end

    % Check numerical validity
    assert(all(isfinite(Xpred(:))), ...
        'Invalid FMO-MPC nominal prediction.');

    % Initial weighted residual
    r = fmoResidual( ...
        Xpred,Uopt,Xref,fmo);

    cost = r.'*r;

    % Initial first-move search basis
    V = fmo.V;

    anchorAccepted = false;

    correctionScale = 0;

    % ============================================================
    % Step 2. Conditional tail optimization
    % ============================================================

    z = Uopt(:);

    % Unconstrained conditional tail correction
    z(fmo.tailIdx) = ...
        z(fmo.tailIdx)-fmo.K*r;

    % Conditional tail optimization on active bounds
    [tail,tangent,faceIterations, ...
        faceActive,faceSuccess] = ...
        fmoConditionalTail( ...
            z(fmo.tailIdx), ...
            fmo.W, ...
            V(fmo.tailIdx,:), ...
            fmo.uLow(fmo.tailIdx), ...
            fmo.uHigh(fmo.tailIdx), ...
            fmo);

    % Recover the complete control sequence
    z(fmo.tailIdx) = tail;

    Uraw = reshape(z,nu,N);

    % Enforce input and steering angle constraints
    Utrial = fmoClip(x0,Uraw,mpc);

    % Nonlinear prediction of the conditional solution
    Xtrial = mpcRollout( ...
        x0,Utrial,plantDT);

    modelRollouts = modelRollouts+1;

    % Evaluate the conditional solution
    rTrial = fmoResidual( ...
        Xtrial,Utrial,Xref,fmo);

    costTrial = rTrial.'*rTrial;

    [feasibleTrial,~] = fmoFeasible( ...
        Utrial,Xtrial,fmo,mpc);

    % Accept the conditional tail correction
    if feasibleTrial && ...
            (costTrial<cost || ~flag)

        Uopt = Utrial;
        Xpred = Xtrial;

        r = rTrial;
        cost = costTrial;

        flag = true;

        anchorAccepted = true;

        % Update the active-face search directions
        % only when clipping has not altered the tail solution
        if max(abs(Uraw(:)-Utrial(:))) ...
                < fmo.clipTol

            V = [eye(nu);
                 tangent];

        end

    end

    % ============================================================
    % Step 3. Nonlinear directional response measurement
    % ============================================================

    % Residual response matrix
    F = zeros(numel(r),nu);

    % State constraint response matrix
    M = zeros(numel(mpc.xIdx)*N,nu);

    for j = 1:nu

        % Full-horizon directional perturbation
        h = fmo.epsFD*reshape(V(:,j),nu,N);

        % Positive and negative perturbations
        Uplus = Uopt+h;
        Uminus = Uopt-h;

        % Nonlinear predictions
        Xplus = mpcRollout( ...
            x0,Uplus,plantDT);

        Xminus = mpcRollout( ...
            x0,Uminus,plantDT);

        modelRollouts = modelRollouts+2;

        % Weighted residual responses
        rPlus = fmoResidual( ...
            Xplus,Uplus,Xref,fmo);

        rMinus = fmoResidual( ...
            Xminus,Uminus,Xref,fmo);

        % Directional residual derivative
        F(:,j) = (rPlus-rMinus) ...
            /(2*fmo.epsFD);

        % Constrained future-state responses
        sPlus = Xplus(mpc.xIdx,2:end);
        sMinus = Xminus(mpc.xIdx,2:end);

        % Directional state constraint derivative
        M(:,j) = ...
            (sPlus(:)-sMinus(:)) ...
            /(2*fmo.epsFD);

    end

    % ============================================================
    % Step 4. Reduced two-dimensional quadratic programming
    % ============================================================

    % Reduced Gauss-Newton Hessian
    H = F.'*F;

    % Reduced gradient
    g = F.'*r;

    % Current control vector
    z = Uopt(:);

    % Current constrained future-state vector
    s = Xpred(mpc.xIdx,2:end);
    s = s(:);

    % Reduced linear inequality constraints
    Aineq = [ V;
             -V;
              M;
             -M];

    bineq = [ ...
        fmo.uHigh-z;
        z-fmo.uLow;
        fmo.stateHigh-s;
        s-fmo.stateLow];

    % Solve the two-dimensional quadratic program
    solverTimer = tic;

    d = fmoPlaneQP( ...
        H,g,Aineq,bineq,fmo);

    solveTime = toc(solverTimer);

    % Recover the full-horizon control correction
    deltaU = reshape(V*d,nu,N);

    % ============================================================
    % Step 5. Nonlinear feasibility and cost verification
    % ============================================================

    for alpha = fmo.stepScales

        % Candidate control sequence
        Utrial = Uopt+alpha*deltaU;

        % Complete nonlinear prediction
        Xtrial = mpcRollout( ...
            x0,Utrial,plantDT);

        modelRollouts = modelRollouts+1;

        % Evaluate the candidate residual
        rTrial = fmoResidual( ...
            Xtrial,Utrial,Xref,fmo);

        costTrial = rTrial.'*rTrial;

        % Nonlinear feasibility check
        [feasibleTrial,~] = fmoFeasible( ...
            Utrial,Xtrial,fmo,mpc);

        % Accept feasible non-increasing corrections
        if feasibleTrial && ...
                (costTrial<=cost+fmo.costTol || ~flag)

            Uopt = Utrial;
            Xpred = Xtrial;

            cost = costTrial;
            correctionScale = alpha;

            break;

        end

    end

    % ============================================================
    % Step 6. Final solution verification and diagnostics
    % ============================================================

    [finalFeasible,maxViolation] = ...
        fmoFeasible(Uopt,Xpred,fmo,mpc);

    % Include the fixed current-state cost
    e0 = x0-Xref(:,1);

    Jopt = cost+e0.'*mpc.Q*e0;

    % Unified solver exit status
    exitflag = double(finalFeasible);

    % Common MPC diagnostics
    info.cost = Jopt;

    info.solveTime = solveTime;

    info.exitflag = exitflag;

    info.iterations = 1;

    info.funcCount = NaN;

    info.firstorderopt = NaN;

    info.maxViolation = maxViolation;

    % FMO-MPC specific diagnostics
    info.onlineQPDim = nu;

    info.modelRollouts = modelRollouts;

    info.faceIterations = faceIterations;

    info.faceActive = faceActive;

    info.faceSuccess = faceSuccess;

    info.anchorAccepted = anchorAccepted;

    info.correctionScale = correctionScale;

end

function Xref = circularReference(t,vRef,Rc,L)
t = t(:).';
theta = vRef / Rc * t;
Xref = [Rc * sin(theta);
        Rc * (1 - cos(theta));
        theta;
        vRef * ones(size(t));
        zeros(size(t));
        vRef / Rc * ones(size(t));
        atan(L / Rc) * ones(size(t))];

end

%% MPC State Prediction
function Xpred = mpcRollout(x0,U,predictionDT)
N = size(U,2);
nx = length(x0);
Xpred = zeros(nx,N+1);
Xpred(:,1) = x0;

for k = 1:N
    Xpred(:,k+1) = predictionDT(Xpred(:,k),U(:,k));
end

end

function c = mpcStateResidual(Xpred,mpc)

% Select constrained future states
Xc = Xpred(mpc.xIdx,2:end);

% Upper and lower state constraints
cUpper = Xc - mpc.xMax;
cLower = mpc.xMin - Xc;
c = [cUpper(:);
     cLower(:)];
end

function qdot = vehicleKinematics(x)
psi = x(3);
vx = x(4);
vy = x(5);
r = x(6);

Xdot = vx * cos(psi) - vy * sin(psi);
Ydot = vx * sin(psi) + vy * cos(psi);
psidot = r;

qdot = [Xdot;
        Ydot;
        psidot];

end

%% Wheel Kinematics
function [vxWheel,vyWheel] = wheelKinematics(x,p)
vx = x(4);
vy = x(5);
r = x(6);

px = p.wheelPos(:,1);
py = p.wheelPos(:,2);

% Wheel velocities in the vehicle body frame
vxWheel = vx - r * py;
vyWheel = vy + r * px;

end

%% Ackermann Steering
function deltaWheel = ackermannSteering(delta,p)
t = tan(delta);

deltaFL = atan2(p.L * t, p.L - p.tf / 2 * t);
deltaFR = atan2(p.L * t, p.L + p.tf / 2 * t);
deltaRL = 0;
deltaRR = 0;

deltaWheel = [deltaFL;
              deltaFR;
              deltaRL;
              deltaRR];

end

%% Nonlinear Tire Dynamics
function [Fbody,Fwheel,alpha] = tireForces(x,u,p)
delta = x(7);
aCmd = u(1);

% Step 1: Wheel velocities
[vxWheel,vyWheel] = wheelKinematics(x,p);

% Step 2: Individual steering angles
deltaWheel = ackermannSteering(delta,p);

% Step 3: Tire slip angles
alpha = atan2(vyWheel,vxWheel) - deltaWheel;

% Step 4: Unsaturated longitudinal and lateral forces
FxRaw = p.b * p.m *aCmd;
FyRaw = -p.Calpha.* alpha;

% Step 5: Smooth friction saturation
forceSquared = FxRaw.^2 + FyRaw.^2;

scale = 1./ sqrt(1 + forceSquared./ (p.Fmax.^2));

FxWheel = scale.* FxRaw;
FyWheel = scale.* FyRaw;

% Forces in individual wheel frames
Fwheel = [FxWheel,FyWheel];

% Step 6: Transform into vehicle body frame
c = cos(deltaWheel);
s = sin(deltaWheel);

FxBody = c.*FxWheel - s.*FyWheel;
FyBody = s.*FxWheel + c.*FyWheel;
Fbody = [FxBody,FyBody];

end

%% Vehicle Dynamics
function dx = vehicleDynamics(x,u,p)
vx = x(4);
vy = x(5);
r = x(6);

% Vehicle kinematics
qdot = vehicleKinematics(x);

% Individual tire forces
Fbody = tireForces(x,u,p);
Fx = Fbody(:,1);
Fy = Fbody(:,2);

% Wheel positions
px = p.wheelPos(:,1);
py = p.wheelPos(:,2);

% Total forces and yaw moment
FxTotal = sum(Fx);
FyTotal = sum(Fy);
MzTotal = sum(px.*Fy - py.*Fx);

% Newton-Euler vehicle dynamics
vxdot = r * vy + FxTotal / p.m;
vydot = -r * vx + FyTotal / p.m;
rdot = MzTotal / p.Iz;

% Steering actuator
deltadot = u(2);

% Complete state derivative
dx = [qdot;
      vxdot;
      vydot;
      rdot;
      deltadot];

end

%% Fourth-Order Runge-Kutta Integration
% Convert continuous-time to discrete-time
% Zero-Order Hold (ZOH) input
function xNext = rk4Step(x,u,h,p)
k1 = vehicleDynamics(x,u,p);
k2 = vehicleDynamics(x + h / 2 * k1,u,p);
k3 = vehicleDynamics(x + h / 2 * k2,u,p);
k4 = vehicleDynamics(x + h * k3,u,p);

xNext = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);

end

function stats = evaluatePerformance(result,mpc)

    X = result.X;
    U = result.U;
    Xref = result.Xref;

    K = size(U,2);

    % ================================================================
    % 1. Lateral tracking performance
    % ================================================================

    E = X-Xref;

    psiRef = Xref(3,:);

    lateralError = -sin(psiRef).*E(1,:) ...
                   +cos(psiRef).*E(2,:);

    % Exclude the common initial state from tracking metrics
    ey = lateralError(2:end);

    stats.lateralRMSE = sqrt(mean(ey.^2));
    stats.maxLateralError = max(abs(ey));

    % ================================================================
    % 2. Closed-loop cumulative cost
    % ================================================================

    Ecost = E(:,1:K);

    stateCost = sum(Ecost.*(mpc.Q*Ecost),1);
    inputCost = sum(U.*(mpc.R*U),1);

    stageCost = stateCost+inputCost;

    stats.closedLoopCost = mpc.Ts*sum(stageCost);

    % ================================================================
    % 3. Computational efficiency
    % ================================================================

    time_ms = 1000*result.onlineTime(:);

    stats.meanOnlineTime = mean(time_ms);

    % P99 using linear interpolation
    sortedTime = sort(time_ms);

    q = 1+0.99*(numel(sortedTime)-1);

    lo = floor(q);
    hi = ceil(q);

    stats.p99OnlineTime = sortedTime(lo) ...
        +(q-lo)*(sortedTime(hi)-sortedTime(lo));

    % ================================================================
    % 4. Actual closed-loop constraint satisfaction
    % ================================================================

    Xc = X(mpc.xIdx,2:end);

    stateViolation = max([ ...
        Xc-mpc.xMax;
        mpc.xMin-Xc],[],1);

    inputViolation = max([ ...
        U-mpc.uMax;
        mpc.uMin-U],[],1);

    actualViolation = max([ ...
        zeros(1,K);
        stateViolation;
        inputViolation],[],1);

    stats.actualViolationRate = ...
        100*mean(actualViolation>mpc.feasTol);

    stats.maxPredictedViolation = ...
        max(result.maxViolation);

    % ================================================================
    % 5. Solver and timing diagnostics
    % ================================================================

    stats.nonpositiveExitRate = ...
        100*mean(result.exitflag<=0);

    stats.deadlineMissRate = ...
        100*mean(result.onlineTime>mpc.Ts);

    % ================================================================
    % 6. Store data for visualization
    % ================================================================

    stats.lateralError = lateralError;
    stats.trackingError = E;
    stats.stageCost = stageCost;

    stats.cumulativeCost = ...
        [0,mpc.Ts*cumsum(stageCost)];

    stats.actualViolation = actualViolation;
    stats.onlineTime_ms = time_ms;

end
