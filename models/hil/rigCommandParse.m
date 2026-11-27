function [command, received, state] = rigCommandParse(bytes, count, state)
%rigCommandParse Read command frames from the bytes the board received (FP-80, format in rigLinkFormat).
%   [command, received, state] = rigCommandParse(bytes, count, state) adds the
%   first `count` entries of the uint8 vector `bytes` to the bytes kept from
%   earlier steps, decodes every complete frame with a good CRC, and returns
%   the newest command and received = true if there was one. Bytes before a
%   sync, frames with a bad CRC and unknown types are skipped; a frame split
%   over several steps is kept until it is complete. command has the fields
%   seq, motor, enable, swingUp (logical), law (uint8), maxVoltage,
%   theta0RefDeg (double), and state counts badFrames. Start with
%   state = rigCommandParserState(). Supports code generation.
%#codegen
F = rigLinkFormat();
N = numel(state.buffer);
command = emptyCommand();
received = false;
for k = 1:min(double(count), numel(bytes))
    if state.used == N                    % full without a frame: keep the newest half
        state.buffer(1:N/2) = state.buffer(N/2+1:N);
        state.used = N/2;
    end
    state.used = state.used + 1;
    state.buffer(state.used) = bytes(k);
end
L = F.commandBytes;
start = 1;
while state.used - start + 1 >= L
    if state.buffer(start) ~= F.sync(1) || state.buffer(start + 1) ~= F.sync(2)
        start = start + 1;
        continue
    end
    body = state.buffer(start + 2:start + L - 3);
    crc = typecast(state.buffer(start + L - 2:start + L - 1), 'uint16');
    if body(1) ~= F.commandType || rigCrc16(body) ~= crc
        state.badFrames = state.badFrames + 1;
        start = start + 1;                 % resync from the next byte
        continue
    end
    flags = body(3);
    command.seq = body(2);
    command.motor = bitand(flags, uint8(1)) ~= 0;
    command.enable = bitand(flags, uint8(2)) ~= 0;
    command.swingUp = bitand(flags, uint8(4)) ~= 0;
    command.law = body(4);
    command.maxVoltage = double(typecast(body(5:8), 'single'));
    command.theta0RefDeg = double(typecast(body(9:12), 'single'));
    received = true;
    start = start + L;
end
left = state.used - start + 1;             % keep what is not decoded yet
if start > 1
    state.buffer(1:left) = state.buffer(start:state.used);
    state.used = left;
end
end

function c = emptyCommand()
c = struct('seq', uint8(0), 'motor', false, 'enable', false, 'swingUp', false, ...
    'law', uint8(3), 'maxVoltage', 0, 'theta0RefDeg', 0);
end
