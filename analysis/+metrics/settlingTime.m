function at = settlingTime(t, e, band)
%settlingTime Time after which |e| stays within the band, from the start (FP-87).
%   at = settlingTime(t, e, band): the time (relative to t(1)) of the first
%   sample after the last one outside +-band. 0 if e is never outside, Inf
%   if the last sample is still outside (not settled within the window).
e = e(:);
t = t(:) - t(1);
outside = find(abs(e) > band, 1, "last");
if isempty(outside)
    at = 0;
elseif outside == numel(e)
    at = Inf;
else
    at = t(outside + 1);
end
end
