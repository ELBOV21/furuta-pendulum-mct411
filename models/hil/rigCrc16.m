function crc = rigCrc16(bytes)
%rigCrc16 CRC-16/CCITT-FALSE of a byte vector (poly 0x1021, start 0xFFFF), for the rig link (FP-80).
%   crc = rigCrc16(uint8 bytes) returns a uint16. Check value: "123456789" gives 0x29B1.
%   Supports code generation (the board computes it every step).
%#codegen
crc = uint16(65535);
for k = 1:numel(bytes)
    crc = bitxor(crc, bitshift(uint16(bytes(k)), 8));
    for b = 1:8
        if bitand(crc, uint16(32768)) ~= 0
            crc = bitxor(bitshift(crc, 1), uint16(4129));   % 0x1021
        else
            crc = bitshift(crc, 1);
        end
    end
end
end
