function value = maxDeviation(e)
%maxDeviation Largest |e| (FP-87). e is the error from the reference, in any unit.
value = max(abs(e(:)));
end
