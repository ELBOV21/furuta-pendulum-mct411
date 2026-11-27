function frame = rigCommandPack(seq, motor, enable, swingUp, law, maxVoltage, theta0RefDeg)
%rigCommandPack One command frame of the rig link, PC -> board (FP-80, format in rigLinkFormat).
%   frame = rigCommandPack(seq, motor, enable, swingUp, law, maxVoltage, theta0RefDeg)
%   motor, enable, swingUp: logical; law: a ControlLaw or its value;
%   maxVoltage in V; theta0RefDeg in degrees. Returns a 1-by-16 uint8 row.
F = rigLinkFormat();
flags = uint8(logical(motor)) + 2*uint8(logical(enable)) + 4*uint8(logical(swingUp));
body = [F.commandType, uint8(mod(double(seq), 256)), flags, uint8(double(law)), ...
    typecast(single(maxVoltage), 'uint8'), typecast(single(theta0RefDeg), 'uint8')];
frame = [F.sync, body, typecast(rigCrc16(body), 'uint8')];
end
