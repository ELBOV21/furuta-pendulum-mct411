function value = ise(t, e)
%ise Integral of the squared error, integral e^2 dt (FP-87): big errors count more. Trapezoidal.
value = trapz(t(:), e(:).^2);
end
