function at = riseTime(t, e, from, to)
%riseTime Time to go from 90 % to 10 % of the starting error (FP-87, rubric item 3).
%   at = riseTime(t, e) for a response that starts at e(1) and should go to
%   0 (a regulator, as the release and the arm step are): the time between
%   the first sample at or below 90 % of |e(1)| and the first at or below
%   10 %. riseTime(t, e, from, to) uses other fractions. Inf if it never
%   gets below `to`; NaN if the start is 0 (nothing to rise from).
arguments
    t
    e
    from (1,1) double = 0.9
    to (1,1) double = 0.1
end
t = t(:);
e = abs(e(:));
start = e(1);
if start == 0
    at = NaN;
    return
end
k1 = find(e <= from*start, 1);
k2 = find(e <= to*start, 1);
if isempty(k2)
    at = Inf;
else
    at = t(k2) - t(k1);
end
end
