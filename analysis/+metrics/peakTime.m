function at = peakTime(t, e)
%peakTime Time of the overshoot peak, from the start (FP-87).
%   at = peakTime(t, e): when e is furthest past the reference on the far
%   side from where it started (metrics.overshoot); NaN without overshoot.
[~, at] = metrics.overshoot(t, e);
end
