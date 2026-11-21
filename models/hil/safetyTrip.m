function [uMotor, state] = safetyTrip(u, theta0, dtheta0, failedReads, maxVoltage, motorEnable, state, io, Ts)
%safetyTrip Clamp the motor voltage and cut it on a fault (FP-74, re-arm FP-62).
%   [uMotor, state] = safetyTrip(u, theta0, dtheta0, failedReads,
%   maxVoltage, motorEnable, state, io, Ts) runs every step in the
%   hardware harness between the controller and the driver, independent
%   of the controller. While motorEnable is 1 it limits u to +-maxVoltage
%   and trips (uMotor = 0) on the first of:
%     1  the arm past io.tripArmLimit (rad)
%     2  the arm faster than io.tripArmSpeed (rad/s, estimated) for longer
%        than io.tripSpeedTime (s): the gear play makes the motor-side speed
%        estimate rattle above the limit for a few ms (run M, 2026-11-21)
%     3  a failed sensor read (failedReads went up)
%     4  the voltage pinned at maxVoltage for longer than io.tripPinnedTime (s)
%   state.code holds the reason (0 while not tripped).
%
%   Re-arm. Trips 1, 2 and 4 clear on their own once it is safe again for
%   io.rearmTime (s) without a break: the arm inside io.rearmArmLimit, slower
%   than io.rearmSpeed, and the controller asking for exactly 0 V (it does
%   once the pendulum has fallen and the controller is idle). Then lifting
%   the pendulum again starts the next try. Trip 3 stays until motorEnable
%   goes to 0: with a failing sensor the readings cannot be trusted.
%   motorEnable = 0 always gives uMotor = 0 and clears any trip.
%   Start with state = safetyTrip() (no arguments).
%
%   A software trip for the hardware runs. It does not replace the physical
%   emergency stop or the other faults of FP-60.

if nargin == 0
    uMotor = struct(code=0, pinnedSteps=0, failedReads=-1, fastSteps=0, quietSteps=0);
    return
end

if state.failedReads < 0
    state.failedReads = failedReads;   % the count at start is the baseline
end
uMotor = 0;
if motorEnable == 0
    state.code = 0;
    state.pinnedSteps = 0;
    state.fastSteps = 0;
    state.quietSteps = 0;
else
    limit = max(maxVoltage, 0);
    uLimited = min(max(u, -limit), limit);
    if abs(u) >= limit && u ~= 0
        state.pinnedSteps = state.pinnedSteps + 1;
    else
        state.pinnedSteps = 0;
    end
    if abs(dtheta0) > io.tripArmSpeed
        state.fastSteps = state.fastSteps + 1;
    else
        state.fastSteps = 0;
    end
    if state.code == 0
        if abs(theta0) > io.tripArmLimit
            state.code = 1;
        elseif state.fastSteps*Ts > io.tripSpeedTime
            state.code = 2;
        elseif failedReads > state.failedReads
            state.code = 3;
        elseif state.pinnedSteps*Ts > io.tripPinnedTime
            state.code = 4;
        end
        state.quietSteps = 0;
    elseif state.code ~= 3
        safe = abs(theta0) < io.rearmArmLimit && abs(dtheta0) < io.rearmSpeed && u == 0;
        if safe
            state.quietSteps = state.quietSteps + 1;
        else
            state.quietSteps = 0;
        end
        if state.quietSteps*Ts >= io.rearmTime
            state.code = 0;
            state.quietSteps = 0;
            state.pinnedSteps = 0;
            state.fastSteps = 0;
        end
    end
    if state.code == 0
        uMotor = uLimited;
    end
end
state.failedReads = failedReads;
end
