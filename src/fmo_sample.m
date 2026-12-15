function k = fmo_sample(t)
% Map Simulink time in seconds to a zero-based sample.
k = round(t/0.05);
assert(k>=0 && k<=60 && abs(t-k*0.05)<1e-10,'FMO:Grid','Unexpected sample time %.17g.',t);
end
