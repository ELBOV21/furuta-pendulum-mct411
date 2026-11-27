function value = itae(t, e)
%itae Integral of time times the absolute error, integral (t - t0) |e| dt (FP-87).
%   Errors that last count more. Time from the first sample. Trapezoidal.
t = t(:) - t(1);
value = trapz(t, t.*abs(e(:)));
end
