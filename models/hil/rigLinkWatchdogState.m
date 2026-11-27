function state = rigLinkWatchdogState()
%rigLinkWatchdogState Start state of rigLinkWatchdog: no command yet, latched off.
%#codegen
state = struct('age', 1e6, 'latched', true, 'motor', false, 'enable', false, 'swingUp', false, ...
    'law', uint8(3), 'maxVoltage', 0, 'theta0RefDeg', 0, 'cmdSeq', uint8(0));
end
