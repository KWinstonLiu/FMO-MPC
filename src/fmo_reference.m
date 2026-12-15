function signal = fmo_reference(k)
% Time-indexed circular preview and generation time.
% Input: zero-based sample index. Output: [vec(Xref);elapsed seconds], width 148.
c = fmo_prepare();
start = tic;
tPred = k*c.mpc.Ts + (0:c.mpc.N)*c.mpc.Ts;
R = c.reference(tPred);
elapsed = toc(start);
signal = [R(:);elapsed];
end
