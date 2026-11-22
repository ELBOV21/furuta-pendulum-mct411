function [uMotor, state] = safetyTrip(u, theta0, dtheta0, failedReads, maxVoltage, motorEnable, state, io, Ts)
%safetyTrip Clamp the motor voltage and cut it on a fault, until MotorEnable is set to 0 (FP-74).
%   [uMotor, state] = safetyTrip(u, theta0, dtheta0, failedReads,
%   maxVoltage, motorEnable, state, io, Ts) runs every step in the
%   hardware harness between the controller and the driver, independent
%   of the controller. While motorEnable is 1 it limits u to +-maxVoltage
%   and trips (uMotor = 0, latched) on the first of:
%     1  the arm past io.tripArmLimit (rad)
%     2  the arm faster than io.tripArmSpeed (rad/s, estimated)
%     3  a failed sensor read (failedReads went up)
%     4  the voltage pinned at maxVoltage for longer than io.tripPinnedTime (s)
%   state.code holds the reason (0 while not tripped). Setting motorEnable
%   to 0 gives uMotor = 0 and clears the trip; set it to 1 again to retry.
%   Start with state = safetyTrip() (no arguments).
%
%   A software trip for the first hardware runs. It does not replace the
%   physical emergency stop or the other faults of FP-60.

if nargin == 0
    uMotor = struct(code=0, pinnedSteps=0, failedReads=-1);
    return
end

if state.failedReads < 0
    state.failedReads = failedReads;   % the count at start is the baseline
end
uMotor = 0;
if motorEnable == 0
    state.code = 0;
    state.pinnedSteps = 0;
else
    limit = max(maxVoltage, 0);
    uLimited = min(max(u, -limit), limit);
    if abs(u) >= limit && u ~= 0
        state.pinnedSteps = state.pinnedSteps + 1;
    else
        state.pinnedSteps = 0;
    end
    if state.code == 0
        if abs(theta0) > io.tripArmLimit
            state.code = 1;
        elseif abs(dtheta0) > io.tripArmSpeed
            state.code = 2;
        elseif failedReads > state.failedReads
            state.code = 3;
        elseif state.pinnedSteps*Ts > io.tripPinnedTime
            state.code = 4;
        end
    end
    if state.code == 0
        uMotor = uLimited;
    end
end
state.failedReads = failedReads;
end
