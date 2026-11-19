function [theta0, theta1] = countsToAngles(armCounts, pendulumRaw, pendulumHanging, P)
%countsToAngles Rig sensor counts to the conventions' angles (rad).
%   [theta0, theta1] = countsToAngles(armCounts, pendulumRaw, pendulumHanging, P)
%     theta0  arm angle from the encoder counts: 0 where the arm stood when
%             the board started, positive CCW (P.encoderSignArm), not wrapped
%     theta1  pendulum angle from the MT6701 raw angle (0..P.countsPendulum-1).
%             pendulumHanging is the raw angle with the pendulum hanging
%             still, which is theta1 = pi; the result is wrapped to
%             (-pi, pi], 0 upright, positive by P.encoderSignPendulum
%   Used by the Sensors subsystem of models/hil/FurutaHardware.slx.

theta0 = P.encoderSignArm*double(armCounts)*2*pi/P.countsArm;
fromHanging = mod(double(pendulumRaw) - double(pendulumHanging) + P.countsPendulum/2, P.countsPendulum) ...
    - P.countsPendulum/2;
angle = pi + P.encoderSignPendulum*fromHanging*2*pi/P.countsPendulum;
theta1 = pi - mod(pi - angle, 2*pi);
end
