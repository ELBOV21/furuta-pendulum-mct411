function [fraction, longest] = saturation(t, u, limit, tolerance)
%saturation How much of the time u sits at its limit (FP-87).
%   [fraction, longest] = saturation(t, u, limit) with |u| >= limit - tolerance
%   counting as saturated (default tolerance 1 % of the limit): the
%   fraction of the samples, and the longest unbroken stretch in seconds.
arguments
    t
    u
    limit (1,1) double {mustBePositive}
    tolerance (1,1) double = 0.01*limit
end
t = t(:);
at = abs(u(:)) >= limit - tolerance;
fraction = mean(at);
longest = 0;
if any(at)
    edges = diff([false; at; false]);        % +1 where a stretch starts, -1 after it ends
    longest = max(t(edges(2:end) == -1) - t(edges(1:end-1) == 1));
end
end
