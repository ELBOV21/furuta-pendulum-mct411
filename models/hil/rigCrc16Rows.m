function crc = rigCrc16Rows(B)
%rigCrc16Rows rigCrc16 of every row of a uint8 matrix at once, for the PC (FP-80).
%   crc = rigCrc16Rows(B) returns a column of uint16, one CRC-16/CCITT-FALSE
%   per row. Table-driven and vectorised over the rows: the PC checks 200
%   telemetry frames a second, and the bit-by-bit rigCrc16 (fine in C on
%   the board) took most of a CPU core in MATLAB (2026-11-27).
persistent T
if isempty(T)
    T = zeros(256, 1, "uint16");
    for v = 0:255
        T(v + 1) = rigCrc16Byte(v);
    end
end
crc = repmat(uint16(65535), size(B, 1), 1);
for k = 1:size(B, 2)
    index = bitxor(bitshift(crc, -8), uint16(B(:, k)));
    crc = bitxor(bitshift(crc, 8), T(double(index) + 1));
end
end

function c = rigCrc16Byte(v)
% the CRC register after shifting one byte v through it, starting from 0
c = bitshift(uint16(v), 8);
for b = 1:8
    if bitand(c, uint16(32768)) ~= 0
        c = bitxor(bitshift(c, 1), uint16(4129));
    else
        c = bitshift(c, 1);
    end
end
end
