function [frames, rest, badFrames] = rigTelemetryParse(bytes)
%rigTelemetryParse Decode the telemetry frames in a stream of bytes from the rig (FP-80, PC side).
%   [frames, rest, badFrames] = rigTelemetryParse(bytes) decodes every
%   complete frame with a good CRC in the uint8 vector bytes. frames is a
%   table with one row per frame (seq, step, theta0, theta1, xHat (1-by-4),
%   uRequest, u, uMotor, mode, trip, flags, law, gapUs, failedReads,
%   overruns, cmdSeq). rest is the tail that may start a frame (prepend it
%   to the next bytes). badFrames counts sync patterns whose frame failed
%   the CRC or had another type; the reader resyncs from the next byte.
F = rigLinkFormat();
bytes = uint8(bytes(:)');
L = F.telemetryBytes;
starts = [];
badFrames = 0;
k = 1;
n = numel(bytes);
while k + L - 1 <= n
    if bytes(k) == F.sync(1) && bytes(k + 1) == F.sync(2)
        body = bytes(k + 2:k + L - 3);
        if body(1) == F.telemetryType && rigCrc16(body) == typecast(bytes(k + L - 2:k + L - 1), 'uint16')
            starts(end + 1) = k; %#ok<AGROW>
            k = k + L;
            continue
        end
        badFrames = badFrames + 1;
    end
    k = k + 1;
end
rest = bytes(k:end);
% a tail without a sync pair cannot start a frame
lastSync = find(rest(1:end-1) == F.sync(1) & rest(2:end) == F.sync(2), 1);
if isempty(lastSync)
    if ~isempty(rest) && rest(end) == F.sync(1)
        rest = rest(end);
    else
        rest = uint8.empty(1, 0);
    end
else
    rest = rest(lastSync:end);
end
frames = decode(bytes, starts);
end

function T = decode(bytes, starts)
m = numel(starts);
if m == 0
    z = zeros(0, 1);
    T = table(z, z, z, z, zeros(0, 4), z, z, z, z, z, z, z, z, z, z, z, VariableNames=["seq", "step", ...
        "theta0", "theta1", "xHat", "uRequest", "u", "uMotor", "mode", "trip", "flags", "law", ...
        "gapUs", "failedReads", "overruns", "cmdSeq"]);
    return
end
P = zeros(m, 53, "uint8");
for i = 1:m
    P(i, :) = bytes(starts(i) + 3:starts(i) + 55);
end
u16 = @(c) double(typecast(reshape(P(:, c)', 1, []), 'uint16'))';
u32 = @(c) double(typecast(reshape(P(:, c)', 1, []), 'uint32'))';
f32 = @(c) double(reshape(typecast(reshape(P(:, c)', 1, []), 'single'), [], m)');
theta = f32(7:14);
T = table(u16(1:2), u32(3:6), theta(:, 1), theta(:, 2), f32(15:30), ...
    VariableNames=["seq", "step", "theta0", "theta1", "xHat"]);
volts = f32(31:42);
T.uRequest = volts(:, 1);
T.u = volts(:, 2);
T.uMotor = volts(:, 3);
T.mode = double(P(:, 43));
T.trip = double(P(:, 44));
T.flags = double(P(:, 45));
T.law = double(P(:, 46));
T.gapUs = u16(47:48);
T.failedReads = u16(49:50);
T.overruns = u16(51:52);
T.cmdSeq = double(P(:, 53));
end
