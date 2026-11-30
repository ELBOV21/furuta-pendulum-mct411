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
%     3  missed pendulum reads (failedReads went up, pendulumReading):
%        io.tripReadsInARow in a row (3: 15 ms), or more than
%        io.tripReadsPerSecond in the last 200 steps (5 in 1 s). Until then
%        the controller gets the last good angle. One missed read in 200 a
%        second stopped the motor for good before (2026-11-30)
%     4  the voltage pinned at maxVoltage for longer than io.tripPinnedTime (s)
%   state.code holds the reason (0 while not tripped).
%
%   Re-arm. Trips 1, 2 and 4 clear on their own once it is safe again for
%   io.rearmTime (s) without a break: the arm slower than io.rearmSpeed and
%   the controller asking for no more than io.rearmVoltage, with the arm
%   inside io.rearmArmLimit or the request pointing back to the middle.
%   (Asking for exactly 0 V was required before FP-66: the swing-up keeps
%   asking for its kick, so a trip during the swing-up never cleared.) Then
%   the next try starts by itself. Trip 3 stays until motorEnable goes to 0:
%   with a failing sensor the readings cannot be trusted.
%
%   Past io.tripArmLimit, a gentle request back to the middle (at most
%   io.rearmVoltage) does not trip while the arm is not moving outward: the
%   supervisor's Recover mode brings the arm back from there (FP-66). A
%   motor wired the wrong way round still trips: its "back to the middle"
%   moves the arm outward.
%   motorEnable = 0 always gives uMotor = 0 and clears any trip.
%   Start with state = safetyTrip() (no arguments).
%
%   A software trip for the hardware runs, one of the protections of FP-60
%   with the supervisor's SafeStop and Recover and the link's heartbeat
%   (rigLinkWatchdog). There is no hardware emergency stop (team decision):
%   the 12 V switch is the manual stop. docs/rig-checklist.md lists them.

if nargin == 0
    uMotor = struct(code=0, pinnedSteps=0, failedReads=-1, fastSteps=0, quietSteps=0, ...
        missedInARow=0, missed=false(1, 200));
    return
end

if state.failedReads < 0
    state.failedReads = failedReads;   % the count at start is the baseline
end
uMotor = 0;
missedNow = failedReads > state.failedReads;
if missedNow
    state.missedInARow = state.missedInARow + 1;
else
    state.missedInARow = 0;
end
state.missed = [missedNow, state.missed(1:end-1)];
if motorEnable == 0
    state.code = 0;
    state.pinnedSteps = 0;
    state.fastSteps = 0;
    state.quietSteps = 0;
    state.missedInARow = 0;
    state.missed(:) = false;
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
    gentle = abs(u) <= io.rearmVoltage;
    towardMiddle = u*theta0 < 0;
    notOutward = theta0*dtheta0 <= 0 || abs(dtheta0) < io.rearmSpeed;
    if state.code == 0
        if abs(theta0) > io.tripArmLimit && ~(gentle && towardMiddle && notOutward)
            state.code = 1;
        elseif state.fastSteps*Ts > io.tripSpeedTime
            state.code = 2;
        elseif state.missedInARow >= io.tripReadsInARow || sum(state.missed) > io.tripReadsPerSecond
            state.code = 3;
        elseif state.pinnedSteps*Ts > io.tripPinnedTime
            state.code = 4;
        end
        state.quietSteps = 0;
    elseif state.code ~= 3
        safe = abs(dtheta0) < io.rearmSpeed && gentle && (abs(theta0) < io.rearmArmLimit || towardMiddle);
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
