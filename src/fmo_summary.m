function fmo_summary(r,showPlot)
%FMO_SUMMARY Print time and accuracy metrics and optionally plot the run.
s = r.performance;
fprintf('%s | %s | %d control updates\n',r.plant,r.origin,r.terminalCalls);
fprintf('Lateral RMSE %.8f m | Peak %.8f m | Realized cost %.8f\n', ...
    s.lateralRMSE,s.maxLateralError,s.closedLoopCost);
fprintf('Mean online %.3f ms | P99 %.3f ms | Over 50 ms %d/%d\n', ...
    s.meanOnlineTime,s.p99OnlineTime,sum(r.deadlineMiss),r.terminalCalls);
fprintf('Constraint violations | predicted %d | measured %d\n', ...
    sum(r.predictedViolationFlag),sum(r.actualViolationFlag));
if ~showPlot, return; end
figure('Name',['FMO-MPC | ' r.plant],'Color','w','Position',[100 100 960 570]);
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
blue = [0.03 0.34 0.64]; orange = [0.83 0.32 0.08];
nexttile([1 2]);
plot(r.Xref(1,:),r.Xref(2,:),'--','Color',orange,'LineWidth',2); hold on
plot(r.X(1,:),r.X(2,:),'Color',blue,'LineWidth',1.6);
axis equal; grid on; xlabel('X (m)'); ylabel('Y (m)');
legend('Reference','FMO-MPC','Location','northwest','Box','off');
title(r.plant);
nexttile;
plot(r.time,r.lateralError,'Color',blue,'LineWidth',1.6); yline(0,':');
grid on; xlabel('Time (s)'); ylabel('Lateral error (m)');
nexttile;
plot(r.time,r.X(4,:)-r.Xref(4,:),'Color',orange,'LineWidth',1.6); yline(0,':');
grid on; xlabel('Time (s)'); ylabel('Speed error (m/s)');
end
