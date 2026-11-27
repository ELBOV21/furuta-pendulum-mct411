function value = iae(t, e)
%iae Integral of the absolute error, integral |e| dt (FP-87). Trapezoidal, over the given samples.
value = trapz(t(:), abs(e(:)));
end
