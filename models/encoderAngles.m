function [theta0, theta1] = encoderAngles(theta0True, theta1True, P, quantise)
%encoderAngles Angles as the rig's sensors report them: whole counts only.
%   [theta0, theta1] = encoderAngles(theta0True, theta1True, P, quantise)
%   returns the arm and pendulum angles (rad) rounded to the nearest whole
%   count of each sensor, as the ESP32 sees them:
%     arm       Hall encoder after the gearbox, P.countsArm counts per turn
%               (2464, a step of 0.146 deg)
%     pendulum  MT6701 magnetic sensor, P.countsPendulum counts per turn
%               (16384, a step of 0.022 deg)
%   With quantise false the true angles pass through, for comparing against
%   ideal sensors. Wrapping theta1 to (-pi, pi] is done after this.
%
%   Nearest count, not rounding down: the zero of an encoder lies somewhere
%   inside a count, so the error is +-half a count. Rounding down would turn
%   solver round-off just below zero (1e-23 rad) into a whole count.
%   Used by the Sensors subsystem of models/FurutaSimHarness.slx.

if quantise
    step0 = 2*pi/P.countsArm;
    step1 = 2*pi/P.countsPendulum;
    theta0 = step0*round(theta0True/step0);
    theta1 = step1*round(theta1True/step1);
else
    theta0 = theta0True;
    theta1 = theta1True;
end
end
