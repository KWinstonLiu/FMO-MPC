function [u,next,info,U,X] = fmo_control(c,x,Xref,warm)
%FMO_CONTROL Apply the first move and prepare the next warm start.
% x is 7-by-1, Xref is 7-by-21, warm and U are 2-by-20.
clock = tic;
[U,X,info] = c.solve(x,Xref,warm,c.plantDT,c.fmo,c.mpc);
info.algorithmTime = toc(clock);
if info.exitflag <= 0 || info.maxViolation > c.mpc.feasTol
    error('FMO:Feasibility','No acceptable plan. Constraint residual %.3e.',info.maxViolation);
end
u = U(:,1);
next = [U(:,2:end),zeros(c.mpc.nu,1)];
end
