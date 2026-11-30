function [raw, missed, state] = pendulumReading(reading, ok, state, glitchCounts)
%pendulumReading The pendulum's raw angle to use this step, riding through missed reads (FP-74).
%   [raw, missed, state] = pendulumReading(reading, ok, state, glitchCounts)
%   runs once per control step. reading is the MT6701 count, ok whether the
%   read worked. Start with state = pendulumReading() (no arguments).
%
%   A read that failed, or that jumped more than glitchCounts from the last
%   good one (no pendulum can), is missed: raw keeps the last good count.
%   From the third in a row a working read is taken again, jump or not, so
%   that the sensor can recover; it still counts as missed, and by then
%   safetyTrip has cut the motor. raw is -1 until the first good read.
%   Supports code generation.
%#codegen

if nargin == 0
    raw = struct('last', int32(-1), 'streak', int32(0));
    missed = false;
    state = raw;
    return
end
half = int32(8192);                          % half of the MT6701's 16384 counts
missed = ok == 0;
if ~missed && state.last >= 0
    missed = abs(mod(reading - state.last + half, 2*half) - half) > glitchCounts;
end
if missed
    state.streak = min(state.streak + 1, int32(1000));
    if ok ~= 0 && state.streak >= 3
        state.last = reading;
    end
else
    state.streak = int32(0);
    state.last = reading;
end
raw = state.last;
end
