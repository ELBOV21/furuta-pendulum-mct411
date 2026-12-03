function [mean_, rms_] = steadyStateError(t, e, window)
%steadyStateError Mean (and rms) of e over the last `window` seconds (FP-87).
%   [meanError, rmsError] = steadyStateError(t, e, window). The mean is the
%   offset that stays; the rms includes the small oscillation around it.
%   Both are weighted by time (trapezoidal), so uneven samples count right:
%   the simulation's solver takes many short steps where the signal changes
%   fast, and a plain average over its samples overweights those (FP-92).
t = t(:);
e = e(:);
last = t >= t(end) - window;
t = t(last);
e = e(last);
duration = t(end) - t(1);
if duration <= 0
    mean_ = mean(e);
    rms_ = rms(e);
else
    mean_ = trapz(t, e)/duration;
    rms_ = sqrt(trapz(t, e.^2)/duration);
end
end
