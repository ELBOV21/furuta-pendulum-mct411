function [applied, status, state] = rigLinkWatchdog(command, received, state, Ts)
%rigLinkWatchdog What the board applies from the PC's commands, with the heartbeat rule (FP-80).
%   [applied, status, state] = rigLinkWatchdog(command, received, state, Ts)
%   runs once per control step. command and received come from
%   rigCommandParse; start with state = rigLinkWatchdogState().
%
%   The PC sends a command every 0.1 s, so the commands are the heartbeat:
%     - no valid command for rigLinkFormat().timeout (0.5 s): the link is
%       lost, MOTOR, ENABLE and SWING-UP are applied as off and stay off
%       (latched), whatever arrives later ...
%     - ... until a command arrives with MOTOR and ENABLE both off: the
%       operator has switched them off, and the next commands apply again.
%   The board starts latched, so it never runs before the PC has sent "off".
%   MAX VOLTAGE is clamped to [0, maxVoltageLimit], the arm target to
%   +-theta0RefLimitDeg, and an unknown law keeps the previous one.
%
%   applied: motor (0/1 double, for Actuator/MotorEnable), enable, swingUp
%   (logical), law (uint8, ControlLaw value), maxVoltage (V), theta0Ref (rad)
%   status: linkOk, latched (logical), cmdSeq (uint8)
%   Supports code generation.
%#codegen
F = rigLinkFormat();
if received
    state.age = 0;
    state.cmdSeq = command.seq;
    if any(double(command.law) == [1 2 3])
        state.law = command.law;
    end
    state.maxVoltage = min(max(command.maxVoltage, 0), F.maxVoltageLimit);
    state.theta0RefDeg = min(max(command.theta0RefDeg, -F.theta0RefLimitDeg), F.theta0RefLimitDeg);
    if ~command.motor && ~command.enable
        state.latched = false;            % switched off by the operator: armed again
    end
    state.motor = command.motor;
    state.enable = command.enable;
    state.swingUp = command.swingUp;
else
    state.age = min(state.age + Ts, 1e6);
end
linkOk = state.age <= F.timeout;
if ~linkOk
    state.latched = true;
end
on = linkOk && ~state.latched;
applied = struct('motor', double(on && state.motor), 'enable', on && state.enable, ...
    'swingUp', on && state.swingUp, 'law', state.law, 'maxVoltage', state.maxVoltage, ...
    'theta0Ref', state.theta0RefDeg*pi/180);
status = struct('linkOk', linkOk, 'latched', state.latched, 'cmdSeq', state.cmdSeq);
end
