function [pwmByte, dirPin] = voltsToPwm(u, motorEnable, P)
%voltsToPwm Motor voltage to the MD10C's PWM duty byte and DIR pin level.
%   [pwmByte, dirPin] = voltsToPwm(u, motorEnable, P) gives the duty as a
%   byte (0..255) and the DIR pin level for the voltage u (V) the controller
%   asks for. The duty inverts the measured driver map,
%   V = driverGain*duty*Vmax + driverOffset, so the motor gets u (up to the
%   supply). Positive u turns the arm CCW: DIR = P.dirPositive.
%   motorEnable = 0 forces the duty to 0 whatever u is.
%   Used by the Actuator subsystem of models/hil/FurutaHardware.slx.

duty = 0;
if motorEnable > 0.5 && abs(u) > 1e-6
    duty = (abs(u) - P.driverOffset)/(P.driverGain*P.Vmax);
end
duty = min(max(duty, 0), 1);
pwmByte = uint8(round(255*duty));
level = P.dirPositive;
if u < 0
    level = 1 - level;
end
dirPin = uint8(level);
end
