function [xBalance, state] = observerStep(xHat, uMotor, state, E)
%observerStep One step of the state observer for the balance laws (FurutaController/StateEstimate, FP-108).
%   [xBalance, state] = observerStep(xHat, uMotor, state, E) returns the
%   state [theta0; theta1; dtheta0; dtheta1] the balance laws act on. xHat is
%   the measured estimate (angles from the sensors, velocities from
%   velocityStep), uMotor the voltage that was on the motor since the
%   previous sample, E the design (params/observerGains.m). Start with
%   state = observerState().
%
%   Near upright (|theta1| < E.enter, until it passes E.exit) it runs a
%   current observer on the linear upright model at P.Ts:
%     xp = Ad*x + Bd*u              predict one step with the motor voltage
%     x  = xp + L*(theta - C*xp)    correct with the two measured angles
%   x is the state E.n steps ago as the angles show it; the model then runs
%   it E.n steps forward with the voltages since, to make up for the delay
%   the gear play adds between the motor and the pendulum.
%
%   Elsewhere, and always with E.enabled = 0, xBalance is xHat: the linear
%   model does not hold there. Entering the band starts from xHat.
%   Only the balance laws get xBalance. The supervisor, the safety gate, the
%   software trip and the logs keep xHat, so nothing that protects the rig
%   depends on this model.
%   Supports code generation.
%#codegen

state.u = [uMotor, state.u(1:end-1)];     % state.u(j): voltage during the j-th last step
xBalance = xHat;
tilt = abs(xHat(2));
if ~(E.enabled > 0) || ~(tilt < E.exit) || (~state.on && ~(tilt < E.enter))
    state.on = false;
    return
end
if state.on
    xp = E.Ad*state.x + E.Bd*state.u(E.n + 1);
    state.x = xp + E.L*(xHat(1:2) - xp(1:2));
else
    state.on = true;
    state.x = xHat;
end
xBalance = state.x;
for j = E.n:-1:1
    xBalance = E.Ad*xBalance + E.Bd*state.u(j);
end
end
