function T = armTrimGains()
%armTrimGains Slow arm integral added to the LQR and pole-placement laws (FP-66).
%   The pendulum zero is set by the first reading after power-up, taken as
%   hanging: the offset at upright changed from -1.2 deg to +0.4 deg between
%   boots (rig logs 2026-11-22), and the state-feedback laws parked the arm
%   where the offset pushed it (-40 deg in the run that hit the trip). The
%   integral of the arm angle finds any offset by itself, as the PID's arm
%   integral does (params/pidGains.m, same values):
%     uBalance = uLaw + Ki0*int(theta0 - theta0Ref) dt   (not for the PID)
%   Used by FurutaController/BalanceLaws/ArmTrim.
T.Ki0 = 0.3;                    % V/(rad s), as the rig PID
T.iLimit = 3;                   % V, clamp on the integral (anti-windup)
T.resetTheta1 = deg2rad(30);    % rad, held at 0 while |theta1| is larger (not balancing)
end
