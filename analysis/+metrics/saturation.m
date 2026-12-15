function [fraction, longest] = saturation(t, u, limit, tolerance)
%saturation How much of the time u sits at its limit (FP-87).
%   [fraction, longest] = saturation(t, u, limit) with |u| >= limit - tolerance
%   counting as saturated (default tolerance 1 % of the limit): the
%   fraction of the time, and the longest unbroken stretch in seconds. Each
%   sample counts for the time until the next one, so the simulation's
%   uneven solver steps do not overweight the fast parts (FP-92).
arguments
    t
    u
    limit (1,1) double {mustBePositive}
    tolerance (1,1) double = 0.01*limit
end
t = t(:);
at = abs(u(:)) >= limit - tolerance;
duration = t(end) - t(1);
if duration > 0
    fraction = sum(diff(t).*at(1:end-1))/duration;
else
    fraction = mean(at);
end
longest = 0;
if any(at)
    edges = diff([false; at; false]);        % +1 where a stretch starts, -1 after it ends
    longest = max(t(edges(2:end) == -1) - t(edges(1:end-1) == 1));
end
end
