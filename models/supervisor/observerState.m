function state = observerState()
%observerState The start state of observerStep (FP-108): off, no voltage history.
%#codegen
state = struct('on', false, 'x', zeros(4, 1), 'u', zeros(1, 8));   % E.n up to 7
end
