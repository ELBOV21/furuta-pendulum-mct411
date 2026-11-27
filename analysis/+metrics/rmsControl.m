function value = rmsControl(t, u)
%rmsControl RMS of u over time (FP-87): sqrt(integral u^2 dt / duration), trapezoidal.
%   Weighted by time, so uneven samples (the rig's measured step gaps) count right.
t = t(:);
duration = t(end) - t(1);
if duration <= 0
    value = abs(u(1));
else
    value = sqrt(trapz(t, u(:).^2)/duration);
end
end
