function uMotor = driverVoltage(u, P, enabled)
%driverVoltage Voltage the Cytron MD10C puts on the motor for a commanded voltage.
%   uMotor = driverVoltage(u, P, enabled) returns the motor voltage (V) for
%   the controller's command u (V):
%     supply   the duty cannot exceed 1, so |uMotor| <= P.Vmax (12.1 V)
%     loss     the driver loses |P.driverOffset| (0.12 V, identified), so a
%              command below 0.12 V gives no voltage at all: a small deadband
%   The motor's own deadband (it starts only above duty P.dutyStart) is not
%   added here: it comes from the arm's breakaway friction and the brush
%   drop, which the plant models (stickSlip, Vb). With enabled false the
%   command passes through, for comparing against an ideal driver.
%   Used by the Driver subsystem of models/FurutaSimHarness.slx.

if enabled
    uMotor = min(max(u, -P.Vmax), P.Vmax);
    uMotor = sign(uMotor).*max(abs(uMotor) + P.driverOffset, 0);
else
    uMotor = u;
end
end
