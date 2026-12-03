function [frames, rest, badFrames] = rigTelemetryParse(bytes)
%rigTelemetryParse Decode the telemetry frames in a stream of bytes from the rig (FP-80, PC side).
%   [frames, rest, badFrames] = rigTelemetryParse(bytes) decodes every
%   complete frame with a good CRC in the uint8 vector bytes. frames has one
%   row per frame, columns as RigLink.TelemetryColumns (seq, step, theta0, theta1,
%   xHat1..4, uRequest, u, uMotor, mode, trip, flags, law, gapUs,
%   failedReads, overruns, cmdSeq, readRetries), as double. rest is the tail that may
%   start a frame (prepend it to the next bytes). badFrames counts complete
%   frames that failed the CRC or had another type; decoding resyncs on the
%   next sync bytes.
%   Vectorised (rigCrc16Rows): at 200 frames a second a byte-by-byte loop
%   kept MATLAB too busy to answer (2026-11-27).
F = rigLinkFormat();
b = uint8(bytes(:)');
n = numel(b);
L = F.telemetryBytes;
if n < 2
    frames = zeros(0, 20);
    rest = keepTail(b, 1);
    badFrames = 0;
    return
end
candidates = find(b(1:n-1) == F.sync(1) & b(2:n) == F.sync(2));
complete = candidates(candidates + L - 1 <= n);
ok = false(size(complete));
if ~isempty(complete)
    body = b(complete' + (2:L-3));                  % type and payload, one row per candidate
    got = uint16(b(complete + L - 2)) + 256*uint16(b(complete + L - 1));
    got = got(:);                                   % a column, as rigCrc16Rows gives
    ok = (body(:, 1) == F.telemetryType & rigCrc16Rows(body) == got)';
end
% accept good frames that do not overlap an accepted one
accepted = zeros(1, 0);
lastEnd = 0;
for s = complete(ok)
    if s > lastEnd
        accepted(end + 1) = s; %#ok<AGROW>
        lastEnd = s + L - 1;
    end
end
inside = false(size(complete));
for s = accepted
    inside = inside | (complete >= s & complete <= s + L - 1);
end
badFrames = nnz(~ok & ~inside);
frames = decode(b, accepted);
rest = keepTail(b, lastEnd + 1);
end

function rest = keepTail(b, from)
% bytes from `from` on that may still start a frame: from its first sync pair whose frame is not
% complete yet, or a last A5 that may be the first sync byte
F = rigLinkFormat();
tail = b(from:end);
n = numel(tail);
starts = find(tail(1:max(n-1, 0)) == F.sync(1) & tail(2:end) == F.sync(2));
starts = starts(starts + F.telemetryBytes - 1 > n);
if ~isempty(starts)
    rest = tail(starts(1):end);
elseif n > 0 && tail(end) == F.sync(1)
    rest = tail(end);
else
    rest = uint8.empty(1, 0);
end
end

function frames = decode(b, starts)
m = numel(starts);
frames = zeros(m, 20);
if m == 0
    return
end
P = double(b(starts' + (3:57)));                 % payload, one row per frame
u16 = @(c) P(:, c) + 256*P(:, c + 1);
frames(:, 1) = u16(1);                                         % seq
frames(:, 2) = P(:, 3) + 256*P(:, 4) + 65536*P(:, 5) + 16777216*P(:, 6);   % step
raw = uint8(P(:, 7:42))';                                       % 9 singles per frame
frames(:, 3:11) = reshape(double(typecast(raw(:), "single")), 9, m)';   % theta0 theta1 xHat1..4 uRequest u uMotor
frames(:, 12:15) = P(:, 43:46);                                 % mode trip flags law
frames(:, 16) = u16(47);                                        % gapUs
frames(:, 17) = u16(49);                                        % failedReads
frames(:, 18) = u16(51);                                        % overruns
frames(:, 20) = u16(53);                                        % readRetries
frames(:, 19) = P(:, 55);                                       % cmdSeq
end
