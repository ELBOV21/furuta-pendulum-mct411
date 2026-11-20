function [T, ref] = swingVelocityError(run, cutoffs, window)
%swingVelocityError Error of the velocity estimate on a hardware swing, for each cutoff (FP-72, FP-107).
%   [T, ref] = swingVelocityError(run, cutoffs, window) takes a run saved by
%   saveHardwareRun with the step gaps logged (gapUs) and compares the
%   pendulum velocity estimate (velocityEstimate) with a zero-phase
%   reference: a cubic fitted to the 17 samples around each sample, on the
%   real sample times rebuilt from gapUs, differentiated at its centre.
%   Only samples in window, [from to] in s (or only from), count. T has one
%   row per cutoff (Hz):
%     rmsError        the estimate dividing by Ts (the controller until
%                     FP-107) against the reference, rad/s
%     rmsErrorRealDt  the same filter dividing by the measured gap (the
%                     controller since FP-107), rad/s
%     lagMs           the delay that best aligns the estimate with the
%                     reference, in whole steps
%   ref is the reference velocity on the run's grid (NaN where the fit
%   window does not fit).

arguments
    run (1,1) struct
    cutoffs double {mustBePositive}
    window double = [0 Inf]
end

assert(~any(isnan(run.gapUs)), "swingVelocityError:noGaps", ...
    "The run has no step gaps (gapUs): record it with the FP-72 harness.");
theta = unwrap(run.theta1);
tReal = [0; cumsum(double(run.gapUs(2:end)))]*1e-6;
half = 8;
ref = nan(size(theta));
for i = 1 + half:numel(theta) - half
    around = i - half:i + half;
    p = polyfit(tReal(around) - tReal(i), theta(around), 3);
    ref(i) = p(3);
end
if isscalar(window)
    window = [window Inf];
end
used = run.t > window(1) & run.t <= window(2) & ~isnan(ref);
rows = zeros(numel(cutoffs), 4);
for k = 1:numel(cutoffs)
    [v, vRealDt] = velocityEstimate(run.theta1, cutoffs(k), run.Ts, run.gapUs);
    rows(k, :) = [cutoffs(k), rms(v(used) - ref(used)), rms(vRealDt(used) - ref(used)), ...
        bestLag(v(used), ref(used))*run.Ts*1e3];
end
T = array2table(rows, VariableNames=["cutoffHz", "rmsError", "rmsErrorRealDt", "lagMs"]);
end

function lag = bestLag(v, ref)
lags = 0:20;
err = arrayfun(@(L) rms(v(1 + L:end) - ref(1:end - L)), lags);
[~, best] = min(err);
lag = lags(best);
end
