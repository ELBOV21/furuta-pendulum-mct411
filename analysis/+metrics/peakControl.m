function value = peakControl(u)
%peakControl Largest |u| (FP-87), the control effort's peak (V for the motor voltage).
value = max(abs(u(:)));
end
