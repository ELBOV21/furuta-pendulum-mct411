function [percent, at] = overshoot(t, e)
%overshoot Largest excursion past the reference, against the starting error (FP-87).
%   [percent, at] = overshoot(t, e) for a response that starts at e(1) and
%   should go to 0: the largest value of e on the other side of 0, as a
%   percentage of |e(1)|, and the time it happens (relative to t(1)). 0 and
%   NaN if e never crosses 0. A step of the reference is the same with
%   e = output - new reference.
e = e(:);
t = t(:) - t(1);
past = -sign(e(1))*e;                 % positive on the far side of the reference
[peak, i] = max(past);
if peak <= 0 || e(1) == 0
    percent = 0;
    at = NaN;
else
    percent = 100*peak/abs(e(1));
    at = t(i);
end
end
