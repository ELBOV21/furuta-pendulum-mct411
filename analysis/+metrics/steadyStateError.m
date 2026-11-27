function [mean_, rms_] = steadyStateError(t, e, window)
%steadyStateError Mean (and rms) of e over the last `window` seconds (FP-87).
%   [meanError, rmsError] = steadyStateError(t, e, window). The mean is the
%   offset that stays; the rms includes the small oscillation around it.
t = t(:);
e = e(:);
last = t >= t(end) - window;
mean_ = mean(e(last));
rms_ = rms(e(last));
end
